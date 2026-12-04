#!/usr/bin/env python3
"""Score the cl_123 / cl_123s official_real closed-loop gate.

Reads the two arm folders (V4 = main tree, CAND = hill-deletion + ROI tree) run by
run_user with the competition judge, applies the five pass criteria frozen in
GATE.md before driving, and writes a markdown table set plus result_cl.json.
The optional supplementary condition (both arms with the same fork_deadend judge
file) is scored with the same rules but kept separate.

The body-centre lateral re-scoring follows the team's
experiments/eval/lateral_report.py: trajectory columns [t, x, y, s, error], body
offset -0.064 m along the perception-log yaw, local reprojection with a 0.24 m
window.  It is implemented here so the scoring script has no dependency on the
read-only input symlink.

No scipy: the Mann-Whitney two-sided p is an exact permutation test on the
mid-rank sum (ties handled by average ranks), and Fisher's exact p is the usual
hypergeometric two-sided sum.
"""
import argparse
import json
import re
from dataclasses import dataclass, field
from itertools import combinations
from math import comb
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
BODY_OFFSET = -0.064
REPROJECT_WINDOW = 0.24
VIEW_LOW_M = 0.8
LAT_LIMIT_CM = 6.0
LAT_SOFT_CM = 2.0


# ---------------------------------------------------------------- arm / run io
@dataclass
class Run:
    arm: str
    direction: str
    r: int       # run index as written in the folder name (not a trial number)
    directory: Path
    result: dict
    lateral: tuple | None = None
    view: dict | None = None


def read_json(path):
    with open(path, "r") as f:
        return json.load(f)


def discover(arm, root):
    runs = []
    root = Path(root)
    if not root.is_dir():
        return runs
    for d in sorted(root.iterdir()):
        if not d.is_dir() or ".invalid" in d.name:
            continue
        rj = d / "result.json"
        if not rj.is_file():
            continue
        m = re.search(r"_(AB|BA)_r(\d+)$", d.name)
        if not m:
            continue
        try:
            result = read_json(rj)
        except (OSError, ValueError):
            continue
        runs.append(Run(arm, m.group(1), int(m.group(2)), d, result))
    return runs


def valid_runs(runs):
    return [r for r in runs if r.result.get("complete") is not None]


# ------------------------------------------------------------- statistics bits
def average_ranks(values):
    values = np.asarray(values, float)
    order = np.argsort(values, kind="mergesort")
    ranks = np.empty(len(values), float)
    sorted_v = values[order]
    i = 0
    while i < len(sorted_v):
        j = i + 1
        while j < len(sorted_v) and sorted_v[j] == sorted_v[i]:
            j += 1
        ranks[order[i:j]] = 0.5 * (i + j - 1) + 1.0
        i = j
    return ranks


def mann_whitney_exact(a, b):
    """Two-sided exact permutation p for the Mann-Whitney U (average ranks for ties)."""
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    n1, n2 = len(a), len(b)
    if n1 == 0 or n2 == 0:
        return None, None
    ranks = average_ranks(np.concatenate((a, b)))
    observed = ranks[:n1].sum() - n1 * (n1 + 1) / 2.0
    mean = n1 * n2 / 2.0
    total = comb(n1 + n2, n1)
    # Exact distribution of the rank sum over all arm assignments. N <= 20 in this gate.
    extreme = 0
    for idx in combinations(range(n1 + n2), n1):
        u = ranks[list(idx)].sum() - n1 * (n1 + 1) / 2.0
        if abs(u - mean) >= abs(observed - mean) - 1e-12:
            extreme += 1
    p = extreme / total
    return float(observed), float(min(1.0, p))


def fisher_exact_two_sided(a, b, c, d):
    """a,b = CAND complete/fail; c,d = V4 complete/fail."""
    n1, n2 = a + b, c + d
    k = a + c
    n = n1 + n2
    if n == 0:
        return None
    def pmf(x):
        return comb(n1, x) * comb(n2, k - x) / comb(n, k)
    lo, hi = max(0, k - n2), min(k, n1)
    p0 = pmf(a)
    p = sum(pmf(x) for x in range(lo, hi + 1) if pmf(x) <= p0 + 1e-12)
    return float(min(1.0, p))


def median(values):
    return float(np.median(values)) if len(values) else None


def std(values):
    return float(np.std(values, ddof=1)) if len(values) > 1 else None


# ------------------------------------------------------- body-centre lateral
def signed_lateral(xy, s, route, arc):
    idx = np.clip(np.searchsorted(arc, s, side="left") - 1, 0, len(arc) - 2)
    d = route[idx + 1] - route[idx]
    q = route[idx] + np.clip((s - arc[idx]) / (arc[idx + 1] - arc[idx]), 0, 1)[:, None] * d
    dx, dy = (xy - q).T
    cross = d[:, 0] * dy - d[:, 1] * dx
    return np.where(cross < 0, -1.0, 1.0) * np.hypot(dx, dy)


def reproject(points, anchors, route, arc, window=REPROJECT_WINDOW):
    result = np.empty((len(points), 2))
    directions = np.diff(route, axis=0)
    length_sq = (directions * directions).sum(axis=1)
    ds = np.diff(arc)
    for i, (p, anchor) in enumerate(zip(points, anchors)):
        lo, hi = max(arc[0], anchor - window), min(arc[-1], anchor + window)
        first = max(0, int(np.searchsorted(arc, lo, side="right")) - 1)
        last = min(len(ds), int(np.searchsorted(arc, hi, side="left")) + 1)
        sel = slice(first, last)
        delta = directions[sel]
        rel = p - route[sel]
        local_arc = arc[first:last]
        low = np.maximum(0, (lo - local_arc) / ds[sel])
        high = np.minimum(1, (hi - local_arc) / ds[sel])
        valid = low <= high
        raw_t = (rel * delta).sum(axis=1) / length_sq[sel]
        t = np.clip(raw_t, low, high)
        residual = rel - t[:, None] * delta
        distance = np.linalg.norm(residual, axis=1)
        j = int(np.argmin(np.where(valid, distance, np.inf)))
        cross = delta[j, 0] * residual[j, 1] - delta[j, 1] * residual[j, 0]
        if first + j == 0 and raw_t[j] < 0:
            err = cross / np.sqrt(length_sq[0])
        else:
            err = (-1.0 if cross < 0 else 1.0) * distance[j]
        result[i] = local_arc[j] + t[j] * ds[first + j], err
    return result.T


def odom_yaw(directory):
    parts = []
    for p in sorted((directory / "perception_log").glob("chunk_*.npz")):
        try:
            with np.load(p, allow_pickle=False) as log:
                if "pose" in log.files and "t" in log.files:
                    parts.append(np.column_stack((log["t"], log["pose"][:, 2])))
        except (OSError, ValueError):
            continue
    return np.concatenate(parts) if parts else None


def body_heading(directory, time, xy):
    ts = odom_yaw(directory)
    if ts is not None and len(ts) > 1:
        ts = ts[np.isfinite(ts).all(axis=1)]
        order = np.argsort(ts[:, 0], kind="mergesort")
        ts = ts[order]
        keep = np.r_[np.diff(ts[:, 0]) > 0, True]
        ts = ts[keep]
        if len(ts) > 1 and ts[0, 0] - time[0] <= 0.08 and time[-1] - ts[-1, 0] <= 0.08:
            yaw = np.interp(time, ts[:, 0], np.unwrap(ts[:, 1]))
            return yaw, "perception_odom_estimate"
    delta = np.diff(xy, axis=0)
    moving = np.linalg.norm(delta, axis=1) > 0.0005
    if moving.any():
        sample = (time[1:] + time[:-1]) / 2
        heading = np.unwrap(np.arctan2(delta[moving, 1], delta[moving, 0]))
        return np.interp(time, sample[moving], heading), "motion_direction_estimate"
    return np.zeros(len(time)), "unavailable"


def load_route(maps_dir, direction):
    path = Path(maps_dir) / f"official_real_{direction}.json"
    d = read_json(path)
    route = np.asarray(d["centerline"], float)[:, :2]
    arc = np.asarray(d["arc_m"], float)
    return route, arc


def compute_lateral(run, route, arc):
    tp = run.directory / "trajectory.npy"
    if not tp.is_file():
        return None
    a = np.load(tp, allow_pickle=False)
    if a.ndim != 2 or a.shape[1] < 5 or len(a) < 2:
        return None
    keep = np.r_[np.diff(a[:, 0]) > 0, True]
    a = a[keep]
    time, xy = a[:, 0], a[:, 1:3]
    s_axle = np.clip(a[:, 3], arc[0], arc[-1])
    heading, source = body_heading(run.directory, time, xy)
    xy_body = xy + BODY_OFFSET * np.column_stack((np.cos(heading), np.sin(heading)))
    s, signed = reproject(xy_body, s_axle, route, arc)
    return dict(s=s, signed=signed, heading_source=source)


def compute_view(run):
    meta = read_json(run.directory / "perception_log" / "meta.json")
    grid = meta["grid"]
    res = float(grid["res_m"])
    x_far = float(grid["x_far_m"])
    rows, cols = grid["shape"]
    t_all, travel, view = [], [], []
    for p in sorted((run.directory / "perception_log").glob("chunk_*.npz")):
        try:
            with np.load(p, allow_pickle=False) as log:
                if not all(k in log.files for k in ("t", "travel", "valid")):
                    continue
                bits = log["valid"]
                v = np.unpackbits(bits, axis=1)[:, : rows * cols].reshape(-1, rows, cols).astype(bool)
                any_row = v.any(axis=2)
                first = np.argmax(any_row, axis=1)
                none = ~any_row.any(axis=1)
                dist = x_far - first * res
                dist[none] = 0.0
                t_all.append(np.asarray(log["t"], float))
                travel.append(np.asarray(log["travel"], float))
                view.append(dist)
        except (OSError, ValueError):
            continue
    if not view:
        return None
    t = np.concatenate(t_all)
    travel = np.concatenate(travel)
    view = np.concatenate(view)
    return dict(
        t=t,
        travel=travel,
        view=view,
        grid=dict(res_m=res, x_far_m=x_far, shape=[rows, cols]),
        median=float(np.median(view)),
        below=float(np.mean(view < VIEW_LOW_M)),
        n=len(view),
    )


def perception_rate(run):
    ts = []
    used = []
    for p in sorted((run.directory / "perception_log").glob("chunk_*.npz")):
        try:
            with np.load(p, allow_pickle=False) as log:
                if "t" in log.files:
                    ts.append(np.asarray(log["t"], float))
                if "used" in log.files:
                    used.append(np.asarray(log["used"], float))
        except (OSError, ValueError):
            continue
    if not ts:
        return None
    t = np.concatenate(ts)
    t = t[np.isfinite(t)]
    if len(t) < 2 or t[-1] <= t[0]:
        return None
    gaps = np.diff(t) * 1000.0
    return dict(
        fps_sim=float(len(t) / max(t[-1] - t[0], 1e-9)),
        gap_p99_ms=float(np.percentile(gaps, 99)),
        gap_max_ms=float(np.max(gaps)),
        frames=int(len(t)),
        used_frac=float(np.mean(np.concatenate(used))) if used else None,
    )


# ------------------------------------------------------------------ gate logic
def pct(x):
    arr = np.asarray(x, float)
    if arr.ndim == 0:
        return 100.0 * float(arr)
    return 100.0 * arr


def arm_direction_stats(runs, route, arc, directions):
    out = {}
    for d in directions:
        rs = [r for r in runs if r.direction == d]
        if not rs:
            continue
        prog = [float(r.result["progress_m"]) for r in rs]
        complete = [bool(r.result.get("complete")) for r in rs]
        p95 = [pct(r.result["lat_p95"]) for r in rs if r.result.get("lat_p95") is not None]
        mean = [pct(r.result["lat_mean"]) for r in rs if r.result.get("lat_mean") is not None]
        failures = [float(r.result["progress_m"]) for r in rs if not r.result.get("complete")]
        lat_runs = []
        lat_complete = []
        lat_progress = []
        for r in rs:
            if r.lateral is None:
                r.lateral = compute_lateral(r, route[d], arc[d])
            if r.lateral is not None:
                lat_runs.append(r.lateral)
                lat_complete.append(bool(r.result.get("complete")))
                lat_progress.append(float(r.result["progress_m"]))
        view_med = []
        view_below = []
        for r in rs:
            if r.view is None:
                r.view = compute_view(r)
            if r.view is not None:
                view_med.append(r.view["median"])
                view_below.append(r.view["below"])
        out[d] = dict(
            runs=len(rs),
            progress=prog,
            progress_median=median(prog),
            progress_std=std(prog),
            complete=sum(complete),
            complete_each=complete,
            lat_p95=p95,
            lat_p95_median=median(p95),
            lat_mean=mean,
            lat_mean_median=median(mean),
            failures=failures,
            lateral_runs=lat_runs,
            lateral_complete=lat_complete,
            lateral_progress=lat_progress,
            view_run_medians=view_med,
            view_median=median(view_med),
            view_below_each=view_below,
            view_below_run_median=median(view_below),
            view_below_pooled=(float(np.mean(np.concatenate([r.view["view"] < VIEW_LOW_M for r in rs if r.view is not None])))
                               if any(r.view is not None for r in rs) else None),
        )
    return out


def common_interval(stats_by_arm, direction):
    # Both arms share the route only up to the earliest run end; use result.json
    # progress_m (what GATE uses for the comparison interval), then drop 0.5 m.
    ends = []
    for arm_stats in stats_by_arm.values():
        st = arm_stats.get(direction)
        if st and st["progress"]:
            ends.append(float(np.min(st["progress"])))
    if not ends:
        return None, None
    return float(np.min(ends)), float(max(0.0, np.min(ends) - 0.5))


def supplemental_lateral(stats_by_arm, direction):
    end, stat_end = common_interval(stats_by_arm, direction)
    if end is None:
        return None
    result = dict(common_end_m=end, stat_end_m=stat_end)
    for arm, arm_stats in stats_by_arm.items():
        st = arm_stats.get(direction)
        if not st:
            continue
        pooled = []
        per_med, per_p95 = [], []
        for run in st["lateral_runs"]:
            sel = (run["s"] >= 0.0) & (run["s"] <= stat_end)
            e = np.abs(run["signed"][sel])
            if not len(e):
                continue
            pooled.append(e)
            per_med.append(float(np.median(e)))
            per_p95.append(float(np.percentile(e, 95)))
        if pooled:
            e = np.concatenate(pooled)
            result[arm] = dict(
                median=pct(np.median(e)),
                p95=pct(np.percentile(e, 95)),
                max=pct(np.max(e)),
                run_median=median(per_med),
                run_p95=median(per_p95),
                runs=len(per_med),
            )
    return result


def failure_locations(stats_by_arm, direction, cand_arm, v4_arm):
    v4 = stats_by_arm[v4_arm][direction]["failures"]
    cand = stats_by_arm[cand_arm][direction]["failures"]
    new = [p for p in cand if all(abs(p - v) > 0.3 for v in v4)]
    # single-linkage clusters at 0.3 m among the new locations
    clusters = []
    for p in sorted(new):
        if clusters and p - clusters[-1][-1] <= 0.3:
            clusters[-1].append(p)
        else:
            clusters.append([p])
    repeated = [c for c in clusters if len(c) >= 2]
    return dict(
        v4_failures=v4,
        cand_failures=cand,
        new_locations=new,
        new_clusters=clusters,
        repeated_new=repeated,
        pass_=len(repeated) == 0,
    )


def judge(arm_stats, v4_arm, cand_arm):
    result = {}
    for d in arm_stats[v4_arm]:
        v4 = arm_stats[v4_arm][d]
        ca = arm_stats[cand_arm].get(d)
        if ca is None:
            continue
        prog_diff = ca["progress_median"] - v4["progress_median"]
        p_prog = mann_whitney_exact(ca["progress"], v4["progress"])[1]
        fisher = fisher_exact_two_sided(ca["complete"], ca["runs"] - ca["complete"],
                                        v4["complete"], v4["runs"] - v4["complete"])
        p95_diff = ca["lat_p95_median"] - v4["lat_p95_median"]
        mean_diff = ca["lat_mean_median"] - v4["lat_mean_median"]
        fail = failure_locations(arm_stats, d, cand_arm, v4_arm)
        view_diff = ca["view_median"] - v4["view_median"]
        below_diff = ca["view_below_pooled"] - v4["view_below_pooled"]
        checks = {
            "progress": dict(
                v4=v4["progress_median"], cand=ca["progress_median"], diff=prog_diff,
                threshold=-0.30, p=p_prog,
                pass_=ca["progress_median"] >= v4["progress_median"] - 0.30,
            ),
            "complete": dict(
                v4=f"{v4['complete']}/{v4['runs']}", cand=f"{ca['complete']}/{ca['runs']}",
                v4_n=v4["complete"], cand_n=ca["complete"], p=fisher,
                pass_=ca["complete"] >= v4["complete"] - 1,
            ),
            "lateral": dict(
                p95_v4=v4["lat_p95_median"], p95_cand=ca["lat_p95_median"], p95_diff=p95_diff,
                mean_v4=v4["lat_mean_median"], mean_cand=ca["lat_mean_median"], mean_diff=mean_diff,
                pass_=(p95_diff <= 0.5 and mean_diff <= 0.3),
            ),
            "failure": fail,
            "view": dict(
                v4=v4["view_median"], cand=ca["view_median"], diff=view_diff,
                below_v4=v4["view_below_pooled"], below_cand=ca["view_below_pooled"],
                below_diff=below_diff,
                pass_=(ca["view_median"] >= v4["view_median"] - 0.02
                       and ca["view_below_pooled"] <= v4["view_below_pooled"] + 0.02),
            ),
        }
        checks["pass"] = all(checks[k]["pass_"] for k in ("progress", "complete", "lateral", "failure", "view"))
        result[d] = checks
    return result


# -------------------------------------------------------------------- figures
def _strip(path):
    from PIL import Image
    im = Image.open(path)
    im.save(path, optimize=True)


def _monotone(x, y):
    good = np.isfinite(x) & np.isfinite(y)
    x, y = np.asarray(x[good], float), np.asarray(y[good], float)
    if len(x) < 2:
        return x, y
    order = np.argsort(x, kind="mergesort")
    x, y = x[order], y[order]
    ux, uy = [], []
    start = 0
    while start < len(x):
        end = start + 1
        while end < len(x) and x[end] == x[start]:
            end += 1
        ux.append(x[start])
        uy.append(float(np.mean(y[start:end])))
        start = end
    return np.asarray(ux), np.asarray(uy)


def _med_curve(series, grid):
    vals = np.full((len(series), len(grid)), np.nan)
    for i, item in enumerate(series):
        x, y = item
        if len(x) < 2:
            continue
        x, y = _monotone(x, y)
        if len(x) < 2:
            continue
        vals[i] = np.interp(grid, x, y, left=np.nan, right=np.nan)
    with np.errstate(all="ignore"):
        return np.nanmedian(vals, axis=0)


def _figure_frame(fig, axes, handles, labels, title, subtitle, bottom=0.30):
    from matplotlib.lines import Line2D  # noqa: F401
    top = 0.78 if subtitle else 0.82
    head = title + ("\n" + subtitle if subtitle else "")
    fig.suptitle(head, fontsize=10.5)
    fig.legend(handles, labels, loc="lower center", ncol=min(max(len(labels), 1), 5),
               fontsize=8, bbox_to_anchor=(0.5, 0.012), frameon=False)
    fig.subplots_adjust(left=0.055, right=0.995, top=top, bottom=bottom, wspace=0.26)


def _plot_lateral(path, stats, arms, directions, title, subtitle=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = {arms[0]: "#1f4e9c", arms[1]: "#c0392b"}
    styles = {arms[0]: dict(ls="-", lw=0.42, alpha=0.14), arms[1]: dict(ls="--", lw=0.55, alpha=0.28)}
    med_styles = {arms[0]: dict(ls="-", lw=2.6), arms[1]: dict(ls="--", lw=1.35)}
    # AB: one panel. BA: common comparison panel (0-7 m) plus a full-range panel
    # holding only the CAND runs that passed the fork, so the post-fork segment is
    # never mixed into the common comparison.
    panels = [("AB", "AB"), ("BA", "common"), ("BA", "full")]
    fig, axes = plt.subplots(1, len(panels), figsize=(14.2, 5.0),
                             gridspec_kw={"width_ratios": [1.15, 1.15, 1.0]})
    handles, labels = [], []

    def add_handle(h, lab):
        if lab not in labels:
            handles.append(h)
            labels.append(lab)

    for ax, (d, kind) in zip(axes, panels):
        if kind == "full":
            st = stats[arms[1]].get(d)
            n_pass = 0
            if st:
                for run, complete, progress in zip(st["lateral_runs"], st["lateral_complete"],
                                                   st["lateral_progress"]):
                    if progress <= 7.0 or not len(run["s"]):
                        continue
                    n_pass += 1
                    h, = ax.plot(run["s"], pct(run["signed"]), color=colors[arms[1]],
                                 lw=0.9, ls="--", alpha=0.55)
                    add_handle(h, f"{arms[1]} post-fork run (faint)")
                    if not complete:
                        k = int(np.argmin(np.abs(run["s"] - progress)))
                        h = ax.scatter(run["s"][k], pct(run["signed"][k]), marker="x", s=26,
                                       color=colors[arms[1]], zorder=4)
                        add_handle(h, "failed run end (departure)")
            ax.axvline(6.72, color="#555555", lw=0.8, ls=":")
            ax.set_xlim(5.0, 15.0)
            total = st["runs"] if st else 0
            ax.set_title(f"BA full range: {arms[1]} {n_pass} of {total} runs passed the fork",
                         fontsize=9)
        else:
            for arm in arms:
                st = stats[arm].get(d)
                if not st:
                    continue
                med_series = []
                for run, complete, progress in zip(st["lateral_runs"], st["lateral_complete"],
                                                   st["lateral_progress"]):
                    s, e = run["s"], pct(run["signed"])
                    h, = ax.plot(s, e, color=colors[arm], **styles[arm])
                    med_series.append((s, e))
                    if not complete and len(s):
                        k = int(np.argmin(np.abs(s - progress)))
                        h = ax.scatter(s[k], e[k], marker="x", s=22, color=colors[arm],
                                       alpha=0.85, zorder=4)
                        add_handle(h, "failed run end (departure)")
                if med_series:
                    end = min(float(np.max(x)) for x, _ in med_series)
                    grid = np.arange(0.0, end + 1e-9, 0.01)
                    h, = ax.plot(grid, _med_curve(med_series, grid), color=colors[arm],
                                 label=f"{arm} median (n={len(med_series)})", **med_styles[arm])
                    add_handle(h, h.get_label())
            ax.set_xlim(0.0, 8.0 if d == "AB" else 7.0)
            ax.set_title(f"official_real {d}" + (" (common 0-7 m)" if d == "BA" else ""), fontsize=9)
        ax.axhline(LAT_SOFT_CM, ls="--", lw=0.8, color="#777777")
        ax.axhline(-LAT_SOFT_CM, ls="--", lw=0.8, color="#777777")
        ax.axhline(LAT_LIMIT_CM, ls="--", lw=1.0, color="#a63f32")
        ax.axhline(-LAT_LIMIT_CM, ls="--", lw=1.0, color="#a63f32")
        ax.set_ylim(-8.0, 8.0)
        ax.set_xlabel("GT centerline arc length s [m]")
        ax.set_ylabel("Lateral error [cm] (+ left)")
        ax.grid(alpha=0.16)
    from matplotlib.lines import Line2D
    add_handle(Line2D([], [], color="#777777", ls="--", lw=0.8), "±2 cm")
    add_handle(Line2D([], [], color="#a63f32", ls="--", lw=1.0), "±6 cm")
    _figure_frame(fig, axes, handles, labels,
                  title + "  (y fixed to ±8 cm; excursions beyond are clipped)", subtitle)
    fig.savefig(path, dpi=135, bbox_inches="tight", pad_inches=0.08)
    plt.close(fig)
    _strip(path)


def _plot_view(path, stats, arms, directions, title, subtitle=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = {arms[0]: "#1f4e9c", arms[1]: "#c0392b"}
    styles = {arms[0]: dict(ls="-", lw=0.42, alpha=0.12), arms[1]: dict(ls="--", lw=0.55, alpha=0.26)}
    med_styles = {arms[0]: dict(ls="-", lw=2.6), arms[1]: dict(ls="--", lw=1.35)}
    fig, axes = plt.subplots(1, len(directions), figsize=(12.4, 4.8))
    if len(directions) == 1:
        axes = [axes]
    handles, labels = [], []

    def add_handle(h, lab):
        if lab not in labels:
            handles.append(h)
            labels.append(lab)

    for ax, d in zip(axes, directions):
        for arm in arms:
            st = stats[arm].get(d)
            if not st:
                continue
            series = []
            for run in st["view_series"]:
                ax.plot(run["travel"], run["view"], color=colors[arm], **styles[arm])
                series.append((run["travel"], run["view"]))
            if series:
                end = min(float(np.max(x)) for x, _ in series)
                grid = np.arange(0.0, end + 1e-9, 0.02)
                h, = ax.plot(grid, _med_curve(series, grid), color=colors[arm],
                             label=f"{arm} median (n={len(series)})", **med_styles[arm])
                add_handle(h, h.get_label())
        h = ax.axhline(VIEW_LOW_M, ls="--", lw=1.0, color="#a63f32")
        add_handle(h, "0.8 m")
        ax.set_xlabel("progress (odom travel) [m]")
        ax.set_ylabel("view distance [m]")
        ax.set_title(f"official_real {d}")
        ax.set_xlim(0.0, 8.0 if d == "AB" else 7.0)
        ax.set_ylim(0.0, 1.4)
        ax.grid(alpha=0.16)
    _figure_frame(fig, axes, handles, labels, title, subtitle)
    fig.savefig(path, dpi=135, bbox_inches="tight", pad_inches=0.08)
    plt.close(fig)
    _strip(path)


def _plot_progress(path, stats, arms, directions, title, subtitle=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = {arms[0]: "#1f4e9c", arms[1]: "#c0392b"}
    fig, ax = plt.subplots(figsize=(8.8, 4.8))
    positions = []
    labels = []
    x = 1.0
    for d in directions:
        for arm in arms:
            st = stats[arm].get(d)
            if not st:
                continue
            positions.append(x)
            labels.append(f"{arm}\n{d}")
            xs = x + np.linspace(-0.31, 0.31, st["runs"]) if st["runs"] > 1 else np.array([x])
            for xi, p, comp in zip(xs, st["progress"], st["complete_each"]):
                ax.scatter(xi, p, s=34 if comp else 22, color=colors[arm],
                           marker="*" if comp else "o",
                           edgecolor="black" if comp else "none", linewidth=0.5, zorder=3)
            ax.hlines(st["progress_median"], x - 0.22, x + 0.22, color=colors[arm], lw=2.0)
            x += 1.0
        x += 0.4
    ax.set_xticks(positions)
    ax.set_xticklabels(labels, fontsize=8)
    ax.set_ylabel("progress_m [m]")
    head = title + ("\n" + subtitle if subtitle else "")
    ax.set_title(head, fontsize=10.5)
    ax.grid(alpha=0.16, axis="y")
    from matplotlib.lines import Line2D
    handles = [
        Line2D([], [], marker="o", ls="", color="gray", label="failed"),
        Line2D([], [], marker="*", ls="", color="gray", markeredgecolor="black", label="complete"),
        Line2D([], [], color="gray", lw=2, label="median"),
    ]
    ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0),
              fontsize=8, frameon=False, borderaxespad=0.0)
    fig.subplots_adjust(left=0.10, right=0.80, top=0.80, bottom=0.14)
    fig.savefig(path, dpi=135, bbox_inches="tight", pad_inches=0.08)
    plt.close(fig)
    _strip(path)


# ----------------------------------------------------------------- markdown
def fmt(x, nd=3):
    return "—" if x is None else f"{x:.{nd}f}"


def table_progress(stats, arms, directions):
    lines = ["| 방향 | 팔 | 주행 수 | progress_m (주행별) | 중앙값 [m] | 표준편차 [m] |",
             "|---|---|---:|---|---:|---:|"]
    for d in directions:
        for arm in arms:
            st = stats[arm].get(d)
            if not st:
                continue
            vals = ", ".join(f"{v:.3f}" for v in st["progress"])
            lines.append(f"| {d} | {arm} | {st['runs']} | {vals} | {st['progress_median']:.3f} | {fmt(st['progress_std'])} |")
    return lines


def table_compare(judge_res, arms, directions):
    v4, ca = arms
    lines = ["| 방향 | V4 중앙값 [m] | CAND 중앙값 [m] | CAND−V4 [m] | Mann–Whitney 양측 p | 판정 |",
             "|---|---:|---:|---:|---:|---|"]
    for d in directions:
        c = judge_res[d]["progress"]
        ok = c["pass_"]
        lines.append(f"| {d} | {c['v4']:.3f} | {c['cand']:.3f} | {c['diff']:+.3f} | {c['p']:.4f} | {'통과' if ok else '벗어남'} |")
    return lines


def table_complete(judge_res, directions):
    lines = ["| 방향 | V4 완주 | CAND 완주 | Fisher 양측 p | 판정 |",
             "|---|---|---|---:|---|"]
    for d in directions:
        c = judge_res[d]["complete"]
        lines.append(f"| {d} | {c['v4']} | {c['cand']} | {c['p']:.4f} | {'통과' if c['pass_'] else '벗어남'} |")
    return lines


def table_lateral(judge_res, supp, arms, directions):
    lines = ["| 방향 | 지표 | V4 중앙값 [cm] | CAND 중앙값 [cm] | CAND−V4 [cm] | 문턱 [cm] | 판정 |",
             "|---|---|---:|---:|---:|---:|---|"]
    for d in directions:
        c = judge_res[d]["lateral"]
        lines.append(f"| {d} | lat_p95 | {c['p95_v4']:.2f} | {c['p95_cand']:.2f} | {c['p95_diff']:+.2f} | ≤ 0.50 | "
                     f"{'통과' if c['p95_diff'] <= 0.5 else '벗어남'} |")
        lines.append(f"| {d} | lat_mean | {c['mean_v4']:.2f} | {c['mean_cand']:.2f} | {c['mean_diff']:+.2f} | ≤ 0.30 | "
                     f"{'통과' if c['mean_diff'] <= 0.3 else '벗어남'} |")
    out = list(lines)
    if supp:
        out.append("")
        out.append("보조(재계산, 차체 중심, 이탈 직전 0.5 m 뺀 공통 진행 구간):")
        out.append("")
        out.append("| 방향 | 공통 구간 [m] | V4 중앙값 [cm] | V4 p95 [cm] | CAND 중앙값 [cm] | CAND p95 [cm] |")
        out.append("|---|---:|---:|---:|---:|---:|")
        for d in directions:
            s = supp.get(d)
            if not s:
                continue
            out.append(f"| {d} | [0, {s['stat_end_m']:.3f}] | {s[arms[0]]['median']:.2f} | {s[arms[0]]['p95']:.2f} | "
                       f"{s[arms[1]]['median']:.2f} | {s[arms[1]]['p95']:.2f} |")
    return out


def table_failure(judge_res, directions):
    lines = ["| 방향 | V4 실패 progress_m | CAND 실패 progress_m | CAND 새 위치 | 같은 새 위치 2회+ | 판정 |",
             "|---|---|---|---|---|---|"]
    for d in directions:
        f = judge_res[d]["failure"]
        v4 = ", ".join(f"{x:.3f}" for x in f["v4_failures"]) or "—"
        ca = ", ".join(f"{x:.3f}" for x in f["cand_failures"]) or "—"
        new = ", ".join(f"{x:.3f}" for x in f["new_locations"]) or "없음"
        new = f"n={len(f['new_locations'])}: {new}"
        rep = ", ".join(f"{x[0]:.3f}×{len(x)}" for x in f["repeated_new"]) or "없음"
        lines.append(f"| {d} | {v4} | {ca} | {new} | {rep} | {'통과' if f['pass_'] else '벗어남'} |")
    return lines


def table_view(stats, judge_res, arms, directions):
    v4, ca = arms
    lines = ["| 방향 | V4 주행별 중앙값 [m] | V4 중앙값의 중앙값 [m] | CAND 주행별 중앙값 [m] | CAND 중앙값의 중앙값 [m] | 차이 [m] | V4 <0.8 m 비율 | CAND <0.8 m 비율 | 차이 [%p] | 판정 |",
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
    for d in directions:
        c = judge_res[d]["view"]
        a = ", ".join(f"{x:.3f}" for x in stats[v4][d]["view_run_medians"])
        b = ", ".join(f"{x:.3f}" for x in stats[ca][d]["view_run_medians"])
        lines.append(f"| {d} | {a} | {c['v4']:.3f} | {b} | {c['cand']:.3f} | {c['diff']:+.3f} | "
                     f"{pct(c['below_v4']):.2f}% | {pct(c['below_cand']):.2f}% | {pct(c['below_diff']):+.2f} | "
                     f"{'통과' if c['pass_'] else '벗어남'} |")
    return lines


def table_verdict(judge_res, directions):
    keys = [("progress", "가"), ("complete", "나"), ("lateral", "다"), ("failure", "라"), ("view", "마")]
    lines = ["| 방향 | (가) 진행 | (나) 완주 | (다) 횡오차 | (라) 새 실패 | (마) 시야 | 결론 |",
             "|---|---|---|---|---|---|---|"]
    for d in directions:
        cells = []
        for k, _ in keys:
            cells.append("통과" if judge_res[d][k]["pass_"] else "벗어남")
        verdict = "폐루프 통과(V4 보다 나쁘지 않음)" if judge_res[d]["pass"] else "통과 못 함"
        lines.append(f"| {d} | {' | '.join(cells)} | {verdict} |")
    return lines


def table_failures(payload, arms):
    rows = [r for r in payload.get("failures", [])]
    if not rows:
        return ["실패 주행 없음."]
    lines = ["| 팔 | 방향 | r | 멈춘 progress_m [m] | result.json reason |",
             "|---|---|---:|---:|---|"]
    for r in sorted(rows, key=lambda x: (x["arm"], x["direction"], x["name"])):
        import re as _re
        m = _re.search(r"_r(\d+)$", r["name"])
        rr = m.group(1) if m else "—"
        lines.append(f"| {r['arm']} | {r['direction']} | {rr} | {r['progress_m']:.3f} | {r['reason']} |")
    return lines


def table_rates(rate_rows):
    lines = ["| 주행 | 팔 | 방향 | fps_sim | gap_p99 [ms] | 프레임 | 무효 재주행 |",
             "|---|---|---|---:|---:|---:|---:|"]
    for r in rate_rows:
        rate = r["rate"] or {}
        fps = "—" if rate.get("fps_sim") is None else f"{rate['fps_sim']:.2f}"
        gap = "—" if rate.get("gap_p99_ms") is None else f"{rate['gap_p99_ms']:.0f}"
        frames = "—" if rate.get("frames") is None else str(rate["frames"])
        lines.append(f"| {r['name']} | {r['arm']} | {r['direction']} | {fps} | {gap} | {frames} | {r['invalid_reruns']} |")
    return lines


# ---------------------------------------------------------------------- main
def score_condition(label, v4_dir, v4_name, cand_dir, cand_name, maps_dir, gate_path,
                    directions, paired, invalid_log, make_figures, out_dir, fig_prefix,
                    lateral_only=False, subtitle=""):
    v4_all = discover(v4_name, v4_dir)
    ca_all = discover(cand_name, cand_dir)
    if paired:
        v4_r = {(r.direction, r.r) for r in v4_all}
        ca_r = {(r.direction, r.r) for r in ca_all}
        common = v4_r & ca_r
        v4_all = [r for r in v4_all if (r.direction, r.r) in common]
        ca_all = [r for r in ca_all if (r.direction, r.r) in common]
    runs = v4_all + ca_all
    route, arc = {}, {}
    for d in directions:
        route[d], arc[d] = load_route(maps_dir, d)
    stats = {
        v4_name: arm_direction_stats(v4_all, route, arc, directions),
        cand_name: arm_direction_stats(ca_all, route, arc, directions),
    }
    arms = (v4_name, cand_name)
    present = [d for d in directions if d in stats[v4_name] and d in stats[cand_name]]
    judge_res = judge(stats, v4_name, cand_name)
    supp_lat = {d: supplemental_lateral(stats, d) for d in present}
    # view series are needed for the figure; gather once (already computed per run)
    for arm in arms:
        for d in present:
            st = stats[arm][d]
            st["view_series"] = [r.view for r in runs if r.arm == arm and r.direction == d and r.view is not None]
    invalid_dirs = {}
    for root in (Path(v4_dir), Path(cand_dir)):
        if root.is_dir():
            try:
                key = str(root.resolve().relative_to(BASE))
            except ValueError:
                key = root.name
            invalid_dirs[key] = sorted(p.name for p in root.iterdir() if p.is_dir() and ".invalid" in p.name)
    invalid_log_lines = 0
    invalid_log_exists = bool(invalid_log and Path(invalid_log).is_file())
    if invalid_log_exists:
        invalid_log_lines = sum(1 for line in Path(invalid_log).read_text().splitlines() if line.strip())
    rate_rows = []
    for r in runs:
        rate_rows.append(dict(
            name=r.directory.name, arm=r.arm, direction=r.direction,
            rate=perception_rate(r),
            invalid_reruns=0,
        ))
    gate_sha = None
    if gate_path and Path(gate_path).is_file():
        import hashlib
        gate_sha = hashlib.sha256(Path(gate_path).read_bytes()).hexdigest()[:16]
    payload = dict(
        label=label,
        gate_sha256_16=gate_sha,
        pairs=len(v4_all),
        arms={a: dict(runs=sum(len(stats[a][d]["progress"]) for d in present)) for a in arms},
        directions=present,
        stats=stats,
        judge=judge_res,
        supplementary_lateral=supp_lat,
        rates=rate_rows,
        invalid=dict(log_exists=invalid_log_exists, log_lines=invalid_log_lines, dirs=invalid_dirs),
        common_end_m={d: common_interval(stats, d)[0] for d in present},
        failures=[dict(name=r.directory.name, arm=r.arm, direction=r.direction,
                       progress_m=float(r.result["progress_m"]),
                       reason=str(r.result.get("reason", "")))
                  for r in runs if not r.result.get("complete")],
    )
    # strip non-serialisable objects
    for a in arms:
        for d in present:
            stats[a][d].pop("lateral_runs", None)
            stats[a][d].pop("view_series", None)
    if make_figures:
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        lat_path = out_dir / (f"{fig_prefix}_lateral_supp.png" if lateral_only else f"{fig_prefix}_lateral.png")
        _plot_lateral(lat_path, {a: {d: _rehydrate(stats, a, d, runs) for d in present} for a in arms},
                      arms, present, "body-centre lateral error", subtitle)
        payload["figures"] = dict(lateral=str(lat_path.name))
        if not lateral_only:
            view_path = out_dir / f"{fig_prefix}_view.png"
            prog_path = out_dir / f"{fig_prefix}_progress.png"
            _plot_view(view_path, {a: {d: _rehydrate(stats, a, d, runs, view=True) for d in present} for a in arms},
                       arms, present, "furthest valid BEV distance", subtitle)
            _plot_progress(prog_path, stats, arms, present, "progress_m per run", subtitle)
            payload["figures"].update(view=str(view_path.name), progress=str(prog_path.name))
        else:
            prog_path = out_dir / f"{fig_prefix}_progress_supp.png"
            _plot_progress(prog_path, stats, arms, present, "progress_m per run", subtitle)
            payload["figures"].update(progress=str(prog_path.name))
    return payload, stats, judge_res, supp_lat, present, arms, runs


def _rehydrate(stats, arm, direction, runs, view=False):
    """Rebuild the per-run series lists that were popped before JSON serialisation."""
    st = stats[arm][direction]
    st_new = dict(st)
    objects = [r for r in runs if r.arm == arm and r.direction == direction]
    if view:
        st_new["view_series"] = [r.view for r in objects if r.view is not None]
    else:
        chosen = [r for r in objects if r.lateral is not None]
        st_new["lateral_runs"] = [r.lateral for r in chosen]
        st_new["lateral_complete"] = [bool(r.result.get("complete")) for r in chosen]
        st_new["lateral_progress"] = [float(r.result["progress_m"]) for r in chosen]
    return st_new


def render_markdown(payload, stats, judge_res, supp_lat, present, arms):
    lines = []
    lines.append(f"### {payload['label']}")
    lines.append("")
    lines.append("- 유효 주행: " + ", ".join(f"{a} {payload['arms'][a]['runs']}회" for a in arms)
                 + f" (짝 {payload['pairs']})")
    lines.append(f"- GATE sha256 앞 16자리: `{payload['gate_sha256_16']}`")
    lines.append(f"- 공통 비교 구간 끝: " + ", ".join(f"{d} {v:.3f} m" for d, v in payload["common_end_m"].items()))
    lines.append("")
    lines.append("**(가) 진행 거리**")
    lines.extend(table_progress(stats, arms, present))
    lines.append("")
    lines.extend(table_compare(judge_res, arms, present))
    lines.append("")
    lines.append("**(나) 완주 수**")
    lines.extend(table_complete(judge_res, present))
    lines.append("")
    lines.append("**(다) 차체 중심 횡오차 (result.json)**")
    lines.extend(table_lateral(judge_res, supp_lat, arms, present))
    lines.append("")
    lines.append("**(라) 실패 위치**")
    lines.extend(table_failure(judge_res, present))
    lines.append("")
    lines.append("**(마) 시야 거리**")
    lines.append("")
    lines.append("행→앞거리: `x = x_far − row·res` (row 0 = 가장 먼 행, `res=0.005 m`, `x_far=1.3 m`; "
                 "perception/log.py `grid`와 vision.py `bev_to_robot`). 프레임의 시야 = valid가 하나라도 있는 가장 작은 row의 x.")
    lines.extend(table_view(stats, judge_res, arms, present))
    lines.append("")
    lines.append("**판정**")
    lines.extend(table_verdict(judge_res, present))
    lines.append("")
    lines.append("**처리율**")
    lines.extend(table_rates(payload["rates"]))
    lines.append("")
    inv = payload["invalid"]
    inv_text = (f"invalid.log {inv['log_lines']}줄" if inv["log_exists"] else "invalid.log 파일 없음")
    ok_fps = sum(1 for r in payload["rates"] if r["rate"] and r["rate"]["fps_sim"] is not None and r["rate"]["fps_sim"] >= 28.0)
    ok_gap = sum(1 for r in payload["rates"] if r["rate"] and r["rate"]["gap_p99_ms"] is not None and r["rate"]["gap_p99_ms"] <= 67.0)
    n = len(payload["rates"])
    lines.append(f"무효 재주행: {inv_text}, `.invalid_*` 폴더 "
                 f"{sum(len(v) for v in inv['dirs'].values())}개. 처리율 관문: fps_sim ≥ 28 {ok_fps}/{n}, "
                 f"gap_p99 ≤ 67 ms {ok_gap}/{n}.")
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--v4-dir", default=str(BASE / "in" / "runs_v4"))
    ap.add_argument("--v4-name", default="V4")
    ap.add_argument("--cand-dir", default=str(BASE / "in" / "runs_cand"))
    ap.add_argument("--cand-name", default="CAND")
    ap.add_argument("--maps", default=str(BASE / "in" / "maps"))
    ap.add_argument("--gate", default=str(BASE / "in" / "gate_main" / "GATE.md"))
    ap.add_argument("--invalid-log", default=str(BASE / "in" / "gate_main" / "invalid.log"))
    ap.add_argument("--supp-v4-dir", default=str(BASE / "in" / "runs_v4f"))
    ap.add_argument("--supp-v4-name", default="V4F")
    ap.add_argument("--supp-cand-dir", default=str(BASE / "in" / "runs_candf"))
    ap.add_argument("--supp-cand-name", default="CANDF")
    ap.add_argument("--supp-gate", default=str(BASE / "in" / "gate_supp" / "GATE.md"))
    ap.add_argument("--supp-invalid-log", default=str(BASE / "in" / "gate_supp" / "invalid.log"))
    ap.add_argument("--out-dir", default=str(BASE))
    ap.add_argument("--json", default=str(BASE / "result_cl.json"))
    ap.add_argument("--no-fig", action="store_true")
    args = ap.parse_args()

    payload, stats, judge_res, supp_lat, present, arms, runs = score_condition(
        "본 배치(cl_123, 대회 조합 judge)", args.v4_dir, args.v4_name, args.cand_dir, args.cand_name,
        args.maps, args.gate, ("AB", "BA"), False, args.invalid_log, not args.no_fig,
        args.out_dir, "fig_cl", subtitle=("Isaac closed loop, official_real, main batch (planner "
                                           "without fork handling): both arms stop at the fork "
                                           "(AB 7.8 m, BA 6.7 m)"))
    md = render_markdown(payload, stats, judge_res, supp_lat, present, arms)

    # supplementary condition: same judge file on both trees, paired only
    supp_v4 = discover(args.supp_v4_name, args.supp_v4_dir)
    supp_ca = discover(args.supp_cand_name, args.supp_cand_dir)
    v4_r = {(r.direction, r.r) for r in supp_v4}
    ca_r = {(r.direction, r.r) for r in supp_ca}
    n_pairs = len(v4_r & ca_r)
    supp_payload = None
    if n_pairs:
        supp_payload, s_stats, s_judge, s_supp_lat, s_present, s_arms, s_runs = score_condition(
            "보조 조건(cl_123s, 같은 판단 파일 fork_deadend — main 의 judge 아님)",
            args.supp_v4_dir, args.supp_v4_name, args.supp_cand_dir, args.supp_cand_name,
            args.maps, args.supp_gate, ("AB", "BA"), True, args.supp_invalid_log, not args.no_fig,
            args.out_dir, "fig_cl", lateral_only=True,
            subtitle=("Isaac closed loop, official_real, supplementary batch (same fork-aware "
                      "planner file on both arms): most runs continue past the fork"))
        supp_md = render_markdown(supp_payload, s_stats, s_judge, s_supp_lat, s_present, s_arms)
        supp_md += ["", "**실패 주행의 멈춘 위치·result.json reason**", ""]
        supp_md += table_failures(supp_payload, s_arms)
    else:
        supp_md = ["### 보조 조건(cl_123s, 같은 판단 파일 fork_deadend — main 의 judge 아님)", "",
                   f"- 상태: 진행 중 — 완료 짝 {n_pairs}. "
                   f"{args.supp_cand_name} 유효 {len(supp_ca)}주행, {args.supp_v4_name} 유효 {len(supp_v4)}주행.",
                   "- 끝난 짝(두 팔 모두 유효 결과가 있는 같은 방향·r)만 채점하므로 아직 표가 없다."]

    all_lines = []
    all_lines.append("<!-- score_cl.py 출력 시작 -->")
    all_lines.extend(md)
    all_lines.append("")
    all_lines.extend(supp_md)
    all_lines.append("<!-- score_cl.py 출력 끝 -->")
    text = "\n".join(all_lines)
    print(text)

    full = dict(main=payload, supplementary=supp_payload,
                supplementary_status=dict(pairs=n_pairs,
                                          cand_valid=len(supp_ca), v4_valid=len(supp_v4)))
    with open(args.json, "w") as f:
        json.dump(full, f, indent=1, ensure_ascii=False, default=str)
    if supp_payload is not None:
        supp_path = Path(args.json).with_name(Path(args.json).stem + "_supp.json")
        with open(supp_path, "w") as f:
            json.dump(dict(supplementary=supp_payload,
                           supplementary_status=full["supplementary_status"]),
                      f, indent=1, ensure_ascii=False, default=str)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
