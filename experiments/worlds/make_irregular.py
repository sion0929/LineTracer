#!/usr/bin/env python3
"""Irregular twisted maps: free-form curves, not the 22 cm tile grid.

The line is a random turtle program on the official 3.3 m mat:
  arc       radius 0.10-0.45 m, 30-200 deg, left or right
  corner    a sharp turn of 45-135 deg (any angle, not only 90) between short straights
  s-bend    two opposite arcs back to back
  straight  0.05-0.35 m
Pieces are drawn one by one; a piece is kept only if the whole line stays 0.15 m inside the mat
and at least CLEAR away from every earlier part of the line (no crossings, no touching lanes).
Of many candidates, the ones with the most "blind" turn pairs (the next >= 60 deg turn starts
within 35 cm, so while turning the camera, which sees from 0.31 m ahead, has not seen it) are kept.

  python3 experiments/worlds/make_irregular.py        # -> suites/irregular/maps/irregular_*.json

Tuning maps (R8 allows tuning on them), not an evaluation set. No hill, no crossings, no decoys.
"""
import argparse
import json
import math
import random
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gen_cases as GC  # noqa: E402
from make_twisty import blind_pairs  # noqa: E402

MAT = 3.3
MARGIN = 0.15
CLEAR = 0.25          # tile tracks keep lanes 0.44 m apart; this is tighter
SKIP = 0.45           # the newest part of the line (arc length) is exempt from the clearance test


def piece(rng):
    side = rng.choice((1, -1))
    kind = rng.choices(("arc", "corner", "sbend", "straight"), (0.45, 0.30, 0.10, 0.15))[0]
    if kind == "arc":
        return [("A", rng.uniform(0.10, 0.45), side * rng.uniform(30, 200))]
    if kind == "corner":
        return [("S", rng.uniform(0.05, 0.20)), ("SQ", side * rng.uniform(45, 135)), ("S", rng.uniform(0.08, 0.25))]
    if kind == "sbend":
        r, a = rng.uniform(0.12, 0.35), rng.uniform(40, 120)
        return [("A", r, side * a), ("A", r, -side * a)]
    return [("S", rng.uniform(0.05, 0.35))]


def grow(rng, length, tries=60, budget=4000):
    """Random program from (0.33, 0.33) heading +x; returns (program, points) or None."""
    prog = [("S", 0.44)]                              # start straight: the camera cannot see 0.31 m ahead
    pts, _, _ = GC.run_program(prog, x=0.33, y=0.33, h=0.0)
    history = []                                      # earlier (prog, pts) states for backtracking
    steps = 0
    while True:
        arc = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(np.asarray(pts), axis=0).T))])
        if arc[-1] >= length:
            return prog, pts
        ok = False
        for _ in range(tries):
            steps += 1
            if steps > budget:
                return None
            cand = prog + piece(rng)
            new, _, _ = GC.run_program(cand, x=0.33, y=0.33, h=0.0)
            allp = np.asarray(new)
            tail = allp[len(pts):]
            if len(tail) == 0:
                continue
            if (tail < MARGIN).any() or (tail > MAT - MARGIN).any():
                continue
            # every new point keeps CLEAR from every part of the line more than SKIP behind it
            # (arc length), which covers earlier lanes and the new piece folding onto itself
            s_all = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(allp, axis=0).T))])
            near = cKDTree(allp).query_ball_point(tail, CLEAR)
            s_new = s_all[len(pts):]
            if any(s_all[j] < s_i - SKIP for s_i, js in zip(s_new, near) for j in js):
                continue
            history.append((prog, pts))
            prog, pts, ok = cand, new, True
            break
        if not ok:
            # trapped (curled into a corner): undo the last 1-4 pieces and draw again
            if not history:
                return None
            for _ in range(min(len(history), rng.randint(1, 4))):
                prog, pts = history.pop()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--candidates", type=int, default=600)
    ap.add_argument("--keep", type=int, default=10)
    ap.add_argument("--seed", type=int, default=30000)
    ap.add_argument("--min-len", type=float, default=12.0)
    ap.add_argument("--max-len", type=float, default=15.0)
    ap.add_argument("--out", type=Path, default=HERE / "suites" / "irregular")
    a = ap.parse_args()
    rng = random.Random(a.seed)
    found = []
    for i in range(a.candidates):
        g = grow(rng, rng.uniform(a.min_len, a.max_len))
        if g is None:
            continue
        n_turn, blind = blind_pairs(g[1])
        found.append((blind, n_turn, i, g))
    found.sort(key=lambda f: (-f[0], -f[1], f[2]))
    (a.out / "maps").mkdir(parents=True, exist_ok=True)
    names = []
    for rank, (blind, n_turn, i, (prog, pts)) in enumerate(found[:a.keep]):
        name = f"irregular_{rank:02d}"
        kinds = {"arcs": sum(c[0] == "A" for c in prog), "corners": sum(c[0] == "SQ" for c in prog)}
        params = {"turns": n_turn, **kinds, "crossings": 0, "hill": False, "decoys": 0,
                  "blind_pairs": int(blind), "candidate": i, "seed": a.seed, "clearance_m": CLEAR}
        case = {"group": "irregular", "name": name, "mirror": False, "params": params, "feature_s": [0, 0],
                "program": [list(c) for c in prog]}
        meta = GC.write_track(a.out / "maps", name, pts, [], [], [], case, a.seed + i, mat=(MAT, MAT))
        (a.out / "maps" / f"{name}.json").write_text(json.dumps(meta, separators=(",", ":")) + "\n")
        names.append(name)
        print(name, f"{meta['arc_m'][-1]:.2f} m", params)
    (a.out / "list.txt").write_text("".join(f"maps/{n}.json\n" for n in names))
    print("kept", len(found), "of", a.candidates, "; blind pairs median", float(np.median([f[0] for f in found])))


if __name__ == "__main__":
    main()
