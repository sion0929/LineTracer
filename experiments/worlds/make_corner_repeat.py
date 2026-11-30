#!/usr/bin/env python3
"""Tile maps that repeat the official track's first hard corner (S4) four times.

The official S4: a long straight, a quarter arc (r = 11 cm), 2.5 tiles (55 cm) straight, then a
square 90 deg corner in the same direction. The robot reaches the square corner while still
settling from the arc, and the line after it was seen only from far / from the side, so this is
where closed loops stall most (3.45 m, docs/VERSIONS.md). Here the unit runs as a serpentine on
the 15 x 15 official mat: left, right, left, right, then a straight finish.

  python3 experiments/worlds/make_corner_repeat.py            # -> suites/corner_repeat/maps/*.json

Maps: corner4_flat (no hill), corner4_hill (the official hill on the first straight, as on the official track).
Tuning maps (R8 allows tuning on them), not an evaluation set.
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gen_cases as GC  # noqa: E402
import gen_tiles as GT  # noqa: E402

OUT = HERE / "suites" / "corner_repeat"


def serpentine():
    """cells, dirs (heading leaving each cell, index into GT.DIRS), turn kind per cell."""
    cells, dirs, turns = [], [], {}
    lo, hi = GT.LO, GT.HI

    def run(row, cols, d):
        for c in cols:
            cells.append((c, row)); dirs.append(d)

    def unit(col, row, d_in, d_up, d_out):
        # arc at (col, row), 2 straight tiles, square corner at (col, row + 3)
        dirs[-1] = d_up
        turns[len(cells) - 1] = "arc"
        for r in (row + 1, row + 2):
            cells.append((col, r)); dirs.append(d_up)
        cells.append((col, row + 3)); dirs.append(d_out)
        turns[len(cells) - 1] = "sq"

    row = lo
    run(row, range(lo, hi + 1), 0)                       # +x along the first row
    for i in range(4):
        left = i % 2 == 0
        col = hi if left else lo
        unit(col, row, 0 if left else 2, 1, 2 if left else 0)
        row += 3
        cols = range(hi - 1, lo - 1, -1) if left else range(lo + 1, hi + 1)
        run(row, cols, 2 if left else 0)
    dirs[-1] = dirs[-2]
    return cells, dirs, turns


def make(name, hill, seed=0):
    cells, dirs, turns = serpentine()
    # like the official track: the hill (2 tiles up, 2 flat, 2 down) right after the start on the
    # first straight, then 3 straight tiles to the first arc
    hill_k = 3 if hill else None
    prog = GT.program(cells, dirs, {k: turns.get(k, "sq") for k in range(len(cells))}, hill_k)
    pts, ramps, _ = GC.run_program(prog, x=(cells[0][0] + 0.5) * GT.T, y=(cells[0][1] + 0.5) * GT.T, h=0.0)
    for rp in ramps:
        rp["width"] = GT.HILL["width"]
    n_turn = sum(1 for k in range(1, len(cells) - 1) if dirs[k - 1] != dirs[k])
    params = {"tiles": len(cells), "turns": n_turn, "arcs": sum(v == "arc" for v in turns.values()),
              "corners": sum(v == "sq" for v in turns.values()), "crossings": 0, "hill": hill_k is not None,
              "decoys": 0, "unit": "official S4: arc r 0.11, 0.55 m, square corner (x4, L R L R)"}
    case = {"group": "corner_repeat", "name": name, "mirror": False, "params": params, "feature_s": [0, 0]}
    meta = GC.write_track(OUT / "maps", name, pts, [], ramps, [], case, seed, mat=(GT.N * GT.T, GT.N * GT.T))
    meta["case"]["cells"] = [list(c) for c in cells]
    (OUT / "maps" / f"{name}.json").write_text(json.dumps(meta, separators=(",", ":")) + "\n")
    return meta


def main():
    (OUT / "maps").mkdir(parents=True, exist_ok=True)
    names = []
    for name, hill in (("corner4_flat", False), ("corner4_hill", True)):
        meta = make(name, hill)
        names.append(name)
        print(name, f"{meta['arc_m'][-1]:.2f} m", meta["case"]["params"])
    (OUT / "list.txt").write_text("".join(f"maps/{n}.json\n" for n in names))


if __name__ == "__main__":
    main()
