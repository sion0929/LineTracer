#!/usr/bin/env python3
"""AN2 fork check for CAND B->A: rebuild the perception line map around the fork
from perception_log valid/line BEV frames (no camera video) and overlay the
V4 / CAND trajectories on the GT centerline.  Also counts how many detected line
points fall in the main-turn box and in the decoy-branch box.

Output:
  tmp_an2/fig_an2_fork_BA.png   (working copy)
  fig_an2_fork_BA.png           (report copy, same file)
  printed counts
"""
import json
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
IN = BASE / "in"


def load(p):
    with open(p) as f:
        return json.load(f)


def cloud(run, lo=5.5, hi=7.3):
    meta = load(run / "perception_log" / "meta.json")["grid"]
    res = float(meta["res_m"])
    xf, yh = float(meta["x_far_m"]), float(meta["y_half_m"])
    rows, cols = meta["shape"]
    xs, ys = [], []
    for p in sorted((run / "perception_log").glob("chunk_*.npz")):
        with np.load(p, allow_pickle=False) as z:
            if not all(k in z.files for k in ("travel", "pose", "line")):
                continue
            tr = np.asarray(z["travel"], float)
            sel = (tr >= lo) & (tr <= hi)
            if not sel.any():
                continue
            line = np.unpackbits(z["line"][sel], axis=1)[:, : rows * cols].reshape(-1, rows, cols)
            pose = np.asarray(z["pose"], float)[sel]
            for fi in range(len(pose)):
                r_, c_ = np.nonzero(line[fi])
                if not len(r_):
                    continue
                fx = xf - r_ * res
                ly = yh - c_ * res
                co, si = np.cos(pose[fi, 2]), np.sin(pose[fi, 2])
                xs.append(pose[fi, 0] + fx * co - ly * si)
                ys.append(pose[fi, 1] + fx * si + ly * co)
    return np.concatenate(xs), np.concatenate(ys)


def counts(x, y):
    main = (x > 0.12) & (x < 0.48) & (y > 1.55) & (y < 2.06)
    decoy = (x > -0.08) & (x < 0.36) & (y > 2.11) & (y < 2.33)
    return int(main.sum()), int(decoy.sum())


def main():
    m = load(IN / "maps" / "official_real_BA.json")
    cl = np.asarray(m["centerline"], float)[:, :2]
    decoy = np.asarray(m["painted"][5], float)[:, :2]

    v4 = IN / "runs_v4" / "V4_official_real_BA_r2"
    ca = IN / "runs_cand" / "CAND_official_real_BA_r2"
    tv = np.load(v4 / "trajectory.npy", allow_pickle=False)
    tc = np.load(ca / "trajectory.npy", allow_pickle=False)

    xv, yv = cloud(v4)
    xc, yc = cloud(ca)
    for name, x, y in (("V4 r2", xv, yv), ("CAND r2", xc, yc)):
        mn, de = counts(x, y)
        print(f"{name}: line points in main-turn box={mn}, decoy-box={de}, total={len(x)}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (ax, axb) = plt.subplots(1, 2, figsize=(11.0, 4.6), layout="constrained",
                                  gridspec_kw={"width_ratios": [2.1, 1.0]})
    ax.plot(cl[:, 0], cl[:, 1], color="black", lw=1.4, label="GT centerline")
    ax.plot(decoy[:, 0], decoy[:, 1], color="#e08a1e", lw=1.2, ls="--", label="painted decoy branch")
    ax.scatter(xv, yv, s=2, color="#1f4e9c", alpha=0.35, label="V4 line map (5.5-7.3 m)")
    ax.scatter(xc, yc, s=2, color="#c0392b", alpha=0.35, label="CAND line map (5.5-7.3 m)")
    ax.plot(tv[:, 1], tv[:, 2], color="#1f4e9c", lw=2.2, label="V4 r2 trajectory")
    ax.plot(tc[:, 1], tc[:, 2], color="#c0392b", lw=1.4, ls="--", label="CAND r2 trajectory")
    ax.scatter([0.3], [2.1], marker="X", s=60, color="black", zorder=5)
    ax.annotate("fork ~6.72 m", (0.3, 2.1), xytext=(0.75, 2.28),
                arrowprops=dict(arrowstyle="->", lw=0.8), fontsize=8)
    ax.set_xlim(-0.35, 1.05)
    ax.set_ylim(1.35, 2.45)
    ax.set_aspect("equal")
    ax.set_xlabel("odom x [m]")
    ax.set_ylabel("odom y [m]")
    ax.grid(alpha=0.15)
    ax.legend(fontsize=6.5, loc="lower left", ncol=1, framealpha=0.85)
    ax.set_title("BA r2 around the fork: map and trajectory", fontsize=10)

    rng = np.arange(5.0, 7.4, 0.02)
    for t, c, lab in ((tv, "#1f4e9c", "V4 r2"), (tc, "#c0392b", "CAND r2")):
        axb.plot(t[:, 0], t[:, 3], color=c, lw=1.2, label=lab)
    axb.axvline(6.72, color="black", lw=0.8, ls=":")
    axb.set_xlabel("sim time [s]")
    axb.set_ylabel("centerline progress s [m]")
    axb.grid(alpha=0.15)
    axb.legend(fontsize=7)
    axb.set_title("V4 stalls at the fork, CAND r2 continues", fontsize=9)

    tmp = BASE / "tmp_an2"
    tmp.mkdir(exist_ok=True)
    out_tmp = tmp / "fig_an2_fork_BA.png"
    fig.savefig(out_tmp, dpi=140)
    plt.close(fig)

    from PIL import Image
    im = Image.open(out_tmp)
    im.save(BASE / "fig_an2_fork_BA.png", optimize=True)
    print("wrote", BASE / "fig_an2_fork_BA.png")


if __name__ == "__main__":
    main()
