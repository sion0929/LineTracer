#!/usr/bin/env python3
"""AN2 independent re-score of the cl_123 closed-loop batch.

Does NOT import score_cl.py.  Reads each run directory directly:

  * result.json        progress_m, complete, lat_mean, lat_p95, reason
  * trajectory.npy     [t, x, y, s(centerline arc), error(unsigned base->centerline)]
  * perception_log/    t, pose(x,y,yaw), travel, used, valid(packbits)

and re-computes, per arm x direction:
  n, progress median/min/max, complete count, lat_mean/lat_p95 medians,
  view median and share of frames with view < 0.8 m,
  body-centre lateral on the common interval [0, min(progress)-0.5 m],
  Mann-Whitney and Fisher tests with scipy.

The numbers are compared against result_cl.json field by field; mismatches
larger than the printed precision are listed.

Usage:
  nice -n 19 python experiments/hill_roi/closed_loop/an2_check.py
"""
import json
import re
from pathlib import Path

import numpy as np
from scipy import stats

BASE = Path(__file__).resolve().parent
IN = BASE / "in"
BODY = -0.064
WIN = 0.24
LOW = 0.8


def load(path):
    with open(path) as f:
        return json.load(f)


def discover(root, arm):
    runs = {}
    for d in sorted(Path(root).iterdir()):
        if not d.is_dir() or ".invalid" in d.name:
            continue
        rj = d / "result.json"
        if not rj.is_file():
            continue
        m = re.search(r"_(AB|BA)_r(\d+)$", d.name)
        if not m:
            continue
        runs[(m.group(1), int(m.group(2)))] = (arm, d, load(rj))
    return runs


def median(x):
    return float(np.median(x)) if len(x) else None


def route(direction):
    d = load(IN / "maps" / f"official_real_{direction}.json")
    return np.asarray(d["centerline"], float)[:, :2], np.asarray(d["arc_m"], float)


def yaw_series(d):
    ts, ys = [], []
    for p in sorted((d / "perception_log").glob("chunk_*.npz")):
        with np.load(p, allow_pickle=False) as z:
            if "t" in z.files and "pose" in z.files:
                ts.append(np.asarray(z["t"], float))
                ys.append(np.asarray(z["pose"][:, 2], float))
    return np.concatenate(ts), np.concatenate(ys)


def lateral(run_dir, rt, arc):
    a = np.load(run_dir / "trajectory.npy", allow_pickle=False)
    if a.ndim != 2 or a.shape[1] < 5 or len(a) < 2:
        return None
    keep = np.r_[np.diff(a[:, 0]) > 0, True]
    a = a[keep]
    t, xy, s_ax = a[:, 0], a[:, 1:3], a[:, 3]
    ts, ys = yaw_series(run_dir)
    yaw = np.interp(t, ts, np.unwrap(ys))
    body = xy + BODY * np.column_stack((np.cos(yaw), np.sin(yaw)))
    n = len(body)
    s_new = np.empty(n)
    err = np.empty(n)
    dvec = np.diff(rt, axis=0)
    l2 = (dvec * dvec).sum(1)
    ds = np.diff(arc)
    for i in range(n):
        lo, hi = max(arc[0], s_ax[i] - WIN), min(arc[-1], s_ax[i] + WIN)
        j0 = max(0, np.searchsorted(arc, lo, "right") - 1)
        j1 = min(len(ds), np.searchsorted(arc, hi, "left") + 1)
        rel = body[i] - rt[j0:j1]
        raw = (rel * dvec[j0:j1]).sum(1) / l2[j0:j1]
        tt = np.clip(raw, 0.0, 1.0)
        res = rel - tt[:, None] * dvec[j0:j1]
        dist = np.hypot(res[:, 0], res[:, 1])
        k = int(np.argmin(dist))
        cross = dvec[j0 + k, 0] * res[k, 1] - dvec[j0 + k, 1] * res[k, 0]
        if j0 + k == 0 and raw[k] < 0:
            err[i] = cross / np.sqrt(l2[0])
        else:
            err[i] = (-1.0 if cross < 0 else 1.0) * dist[k]
        s_new[i] = arc[j0 + k] + tt[k] * ds[j0 + k]
    return s_new, err


def view_stats(d):
    meta = load(d / "perception_log" / "meta.json")["grid"]
    res = float(meta["res_m"])
    xf = float(meta["x_far_m"])
    rows, cols = meta["shape"]
    vals = []
    for p in sorted((d / "perception_log").glob("chunk_*.npz")):
        with np.load(p, allow_pickle=False) as z:
            if "valid" not in z.files:
                continue
            v = np.unpackbits(z["valid"], axis=1)[:, : rows * cols].reshape(-1, rows, cols)
            anyr = v.any(axis=2)
            first = np.argmax(anyr, axis=1)
            none = ~anyr.any(axis=1)
            dist = xf - first * res
            dist[none] = 0.0
            vals.append(dist)
    v = np.concatenate(vals)
    return float(np.median(v)), float(np.mean(v < LOW)), v


def rates(d):
    ts = []
    for p in sorted((d / "perception_log").glob("chunk_*.npz")):
        with np.load(p, allow_pickle=False) as z:
            if "t" in z.files:
                ts.append(np.asarray(z["t"], float))
    t = np.concatenate(ts)
    g = np.diff(t) * 1000.0
    return len(t) / max(t[-1] - t[0], 1e-9), float(np.percentile(g, 99))


def main():
    ref = load(BASE / "result_cl.json")
    v4 = discover(IN / "runs_v4", "V4")
    ca = discover(IN / "runs_cand", "CAND")
    arms = {"V4": v4, "CAND": ca}
    dirs = ["AB", "BA"]
    rts = {d: route(d) for d in dirs}

    computed = {}
    pooled = {}
    print("== per-run ==")
    print("dir arm r complete reason progress lat_mean_cm lat_p95_cm view_med_m view<0.8 fps gap99")
    for arm, runs in arms.items():
        computed[arm] = {}
        for d in dirs:
            rows = []
            for (dd, r), (_, path, res) in sorted(runs.items()):
                if dd != d:
                    continue
                vm, vb, _ = view_stats(path)
                fps, gap = rates(path)
                rows.append((r, path, res, vm, vb, fps, gap))
                print(f"{d} {arm} {r} {res['complete']} {res['reason'][:22]!r:24s} "
                      f"{res['progress_m']:.3f} {100*res['lat_mean']:.2f} "
                      f"{100*res['lat_p95']:.2f} {vm:.3f} {100*vb:.2f} "
                      f"{fps:.2f} {gap:.0f}")
            computed[arm][d] = rows

    print()
    print("== arm x direction summary (independent) ==")
    summ = {}
    for arm in arms:
        for d in dirs:
            rows = computed[arm][d]
            prog = [r[2]["progress_m"] for r in rows]
            comp = sum(bool(r[2]["complete"]) for r in rows)
            lp95 = [100 * r[2]["lat_p95"] for r in rows]
            lmean = [100 * r[2]["lat_mean"] for r in rows]
            vmed = [r[3] for r in rows]
            vbelow = [r[4] for r in rows]
            summ[(arm, d)] = dict(
                n=len(rows), progress=prog, pmed=median(prog),
                pmin=min(prog), pmax=max(prog), complete=comp,
                lp95med=median(lp95), lmeanmed=median(lmean),
                vmed=median(vmed), vbelow=float(np.mean(vbelow)),
            )
            s = summ[(arm, d)]
            print(f"{arm} {d}: n={s['n']} progress med/min/max="
                  f"{s['pmed']:.3f}/{s['pmin']:.3f}/{s['pmax']:.3f} complete={comp} "
                  f"lat_p95 med={s['lp95med']:.2f}cm lat_mean med={s['lmeanmed']:.2f}cm "
                  f"view med={s['vmed']:.3f}m below={100*s['vbelow']:.2f}%")

    print()
    print("== tests (scipy) ==")
    for d in dirs:
        a = summ[("CAND", d)]["progress"]
        b = summ[("V4", d)]["progress"]
        try:
            mw = stats.mannwhitneyu(a, b, alternative="two-sided", method="auto")
            mw_e = stats.mannwhitneyu(a, b, alternative="two-sided", method="exact")
            print(f"{d} progress CAND-V4 diff={summ[('CAND',d)]['pmed']-summ[('V4',d)]['pmed']:+.3f} "
                  f"MW auto p={mw.pvalue:.4f} exact p={mw_e.pvalue:.4f}")
        except ValueError as e:
            print(f"{d} MW error {e}")
        ca_c = summ[("CAND", d)]["complete"]
        v4_c = summ[("V4", d)]["complete"]
        ca_n = summ[("CAND", d)]["n"]
        v4_n = summ[("V4", d)]["n"]
        tab = [[ca_c, ca_n - ca_c], [v4_c, v4_n - v4_c]]
        print(f"{d} complete table {tab} Fisher p={stats.fisher_exact(tab)[1]:.4f}")

    print()
    print("== common-interval body-centre lateral (independent) ==")
    supp = {}
    for d in dirs:
        end = min(min(summ[(a, d)]["progress"]) for a in arms)
        stat_end = max(0.0, end - 0.5)
        supp[d] = dict(common_end=end, stat_end=stat_end)
        print(f"{d} common_end={end:.3f} stat_end={stat_end:.3f}")
        for arm in arms:
            med, p95, runmed, runp95 = [], [], [], []
            for r, path, res, *_ in computed[arm][d]:
                if res["progress_m"] < 1.0:
                    continue
                lat = lateral(path, *rts[d])
                if lat is None:
                    continue
                s, e = lat
                sel = (s >= 0) & (s <= stat_end)
                ae = np.abs(e[sel])
                if not len(ae):
                    continue
                med.append(ae)
                runmed.append(float(np.median(ae)))
                runp95.append(float(np.percentile(ae, 95)))
            allae = np.concatenate(med) if med else np.array([])
            supp[d][arm] = dict(
                median=100 * float(np.median(allae)), p95=100 * float(np.percentile(allae, 95)),
                run_median=100 * median(runmed), run_p95=100 * median(runp95),
                runs=len(runmed))
            print(f"  {arm}: runs={len(runmed)} pooled median={supp[d][arm]['median']:.2f}cm "
                  f"p95={supp[d][arm]['p95']:.2f}cm run-median={supp[d][arm]['run_median']:.2f} "
                  f"run-p95={supp[d][arm]['run_p95']:.2f}")

    print()
    print("== comparison with result_cl.json ==")
    bad = []
    for arm, key in (("V4", "V4"), ("CAND", "CAND")):
        for d in dirs:
            s = summ[(arm, d)]
            r = ref["main"]["stats"][key][d]
            for name, got, exp, tol in (
                ("progress_median", s["pmed"], r["progress_median"], 0.0015),
                ("complete", s["complete"], r["complete"], 0),
                ("lat_p95_median", s["lp95med"], r["lat_p95_median"], 0.011),
                ("lat_mean_median", s["lmeanmed"], r["lat_mean_median"], 0.011),
                ("view_median", s["vmed"], r["view_median"], 0.0015),
                ("view_below_pooled_pct", 100 * s["vbelow"], 100 * r["view_below_pooled"], 0.011),
            ):
                if abs(got - exp) > tol:
                    bad.append(f"{arm} {d} {name}: got {got} expected {exp}")
    for d in dirs:
        ref_lat = ref["main"]["supplementary_lateral"][d]
        if abs(supp[d]["stat_end"] - ref_lat["stat_end_m"]) > 0.0015:
            bad.append(f"{d} stat_end: got {supp[d]['stat_end']} expected {ref_lat['stat_end_m']}")
        for arm in arms:
            if arm not in ref_lat:
                continue
            for name in ("median", "p95"):
                if abs(supp[d][arm][name] - ref_lat[arm][name]) > 0.02:
                    bad.append(f"{d} {arm} supp {name}: got {supp[d][arm][name]:.3f} "
                               f"expected {ref_lat[arm][name]:.3f}")
    if not bad:
        print("all compared fields match within display precision")
    else:
        print("MISMATCHES:")
        for b in bad:
            print(" -", b)

    print()
    print("== B->A runs that passed the fork (> 7 m) ==")
    for arm in arms:
        for r, path, res, *_ in computed[arm]["BA"]:
            if res["progress_m"] > 7.0:
                print(f"{arm} r{r}: progress={res['progress_m']:.3f} complete={res['complete']} "
                      f"reason={res['reason']!r} sim_sec={res['sim_sec']}")

    print()
    print("== rates gate ==")
    for arm in arms:
        n = ok = okg = 0
        for d in dirs:
            for r, path, res, vm, vb, fps, gap in computed[arm][d]:
                n += 1
                ok += fps >= 28.0
                okg += gap <= 67.0
        print(f"{arm}: fps>=28 {ok}/{n}, gap<=67 {okg}/{n}")


if __name__ == "__main__":
    main()
