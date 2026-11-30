#!/usr/bin/env python3
"""Twisty tile maps: the line turns almost every tile, so the next piece is often out of view.

Same 15 x 15 official mat, 22 cm tiles, pieces and lane clearance as gen_tiles.py, but the random
walk prefers turning (p_straight 0.05). Many candidates are drawn; the ones with the most
"blind" turn pairs (the next >= 60 deg turn starts within 35 cm of the previous one, so while
turning the camera, which sees from 0.31 m ahead, has not seen the next line yet) are kept.

  python3 experiments/worlds/make_twisty.py            # -> suites/twisty/maps/twisty_*.json

Tuning maps (R8 allows tuning on them), not an evaluation set. Up to 2 crossings (official 1), no hill
(a twisty walk has no 10-tile straight for it), no decoys (route choice is planning's job).
"""
import argparse
import json
import math
import random
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gen_cases as GC  # noqa: E402
import gen_tiles as GT  # noqa: E402


def blind_pairs(points, gap=0.35, step=0.02):
    """(turns >= 60 deg, pairs whose straight gap < gap) along a centreline."""
    c = np.asarray([p[:2] for p in points], float)
    d = np.diff(c, axis=0)
    seg = np.hypot(*d.T)
    keep = seg > 1e-4
    d, s = d[keep], np.concatenate([[0], np.cumsum(seg[keep])])
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    ss = np.arange(0, s[-1], step)
    hh = np.interp(ss, s[:-1], h)
    turning = np.abs(np.gradient(hh, step)) > 3.0          # tighter than ~0.33 m radius
    events, start = [], None
    for k, t in enumerate(turning):
        if t and start is None:
            start = k
        if not t and start is not None:
            events.append((ss[start], ss[k], hh[k] - hh[start]))
            start = None
    events = [e for e in events if abs(e[2]) > math.radians(60)]
    blind = sum(b[0] - a[1] < gap for a, b in zip(events, events[1:]))
    return len(events), blind


def candidate(rng, length, p_arc, max_cross):
    r = GT.walk(rng, length, max_cross, p_straight=0.05)
    if not r:
        return None
    cells, dirs, cross = r
    turns = {k: ("arc" if rng.random() < p_arc else "sq") for k in range(len(cells))}
    prog = GT.program(cells, dirs, turns, None)
    pts, ramps, _ = GC.run_program(prog, x=(cells[0][0] + 0.5) * GT.T, y=(cells[0][1] + 0.5) * GT.T, h=0.0)
    return cells, dirs, cross, turns, pts


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--candidates", type=int, default=1000)
    ap.add_argument("--keep", type=int, default=10)
    ap.add_argument("--max-cross", type=int, default=2)        # official has 1
    ap.add_argument("--seed", type=int, default=20000)       # gen_tiles seeds: 0, 101, 1000-1750
    ap.add_argument("--min-tiles", type=int, default=60)
    ap.add_argument("--max-tiles", type=int, default=72)     # official ~ 71 tiles
    ap.add_argument("--p-arc", type=float, default=0.5)
    ap.add_argument("--out", type=Path, default=HERE / "suites" / "twisty")
    a = ap.parse_args()
    rng = random.Random(a.seed)
    found = []
    for i in range(a.candidates):
        c = candidate(rng, rng.randint(a.min_tiles, a.max_tiles), a.p_arc, a.max_cross)
        if c is None:
            continue
        n_turn, blind = blind_pairs(c[4])
        found.append((blind, n_turn, i, c))
    # half the maps: the most blind pairs among those with a crossing (official has one; a crossing
    # breaks the staircase, so these have fewer blind pairs); the other half: the most blind pairs
    by_blind = sorted(found, key=lambda f: (-f[0], -f[1], f[2]))
    with_cross = [f for f in by_blind if f[3][2]][:a.keep // 2]
    picked = with_cross + [f for f in by_blind if f not in with_cross][:a.keep - len(with_cross)]
    (a.out / "maps").mkdir(parents=True, exist_ok=True)
    names = []
    for rank, (blind, n_turn, i, (cells, dirs, cross, turns, pts)) in enumerate(picked):
        name = f"twisty_{rank:02d}"
        n_arc = sum(1 for k in range(1, len(cells) - 1) if dirs[k - 1] != dirs[k] and turns[k] == "arc")
        n_tt = sum(1 for k in range(1, len(cells) - 1) if dirs[k - 1] != dirs[k])
        params = {"tiles": len(cells), "turns": n_tt, "arcs": n_arc, "corners": n_tt - n_arc,
                  "crossings": len(cross), "hill": False, "decoys": 0, "blind_pairs": int(blind),
                  "candidate": i, "seed": a.seed}
        case = {"group": "twisty", "name": name, "mirror": False, "params": params, "feature_s": [0, 0]}
        meta = GC.write_track(a.out / "maps", name, pts, [], [], [], case, a.seed + i, mat=(GT.N * GT.T, GT.N * GT.T))
        meta["case"]["cells"] = [list(c) for c in cells]
        (a.out / "maps" / f"{name}.json").write_text(json.dumps(meta, separators=(",", ":")) + "\n")
        names.append(name)
        print(name, f"{meta['arc_m'][-1]:.2f} m", params)
    (a.out / "list.txt").write_text("".join(f"maps/{n}.json\n" for n in names))
    print("blind pairs over all candidates: median", float(np.median([f[0] for f in found])), "n", len(found))


if __name__ == "__main__":
    main()
