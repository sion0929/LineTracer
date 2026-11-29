"""pytest for path_map: bridging rules and 'path_map never loses raw line'.
PYTHONPATH=src/line_follower:experiments/eval python -m pytest -q experiments/eval/test_path_map.py"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import path_map as PM  # noqa: E402

CELL = 0.005
W = 4      # line width in cells (2 cm)


def hline(img, y, x0, x1):
    img[y - W // 2:y + W // 2, x0:x1] = True


def vline(img, x, y0, y1):
    img[y0:y1, x - W // 2:x + W // 2] = True


def blank():
    return np.zeros((200, 400), bool)


def test_aligned_10cm_gap_is_bridged():
    raw = blank()
    hline(raw, 100, 20, 150)
    hline(raw, 100, 170, 300)                   # 20 cells = 10 cm gap
    r = PM.build(raw)
    assert r.bridges.sum() > 0
    assert r.line[98:102, 150:170].any(axis=0).all()          # gap closed over its whole width
    assert (r.state[r.bridges] == PM.BRIDGE).all()


def test_offset_parallel_line_not_bridged():
    raw = blank()
    hline(raw, 60, 20, 150)
    hline(raw, 100, 170, 300)                   # 8 cm sideways offset, 10 cm gap
    assert PM.build(raw).bridges.sum() == 0


def test_20cm_gap_not_bridged():
    raw = blank()
    hline(raw, 100, 20, 130)
    hline(raw, 100, 170, 300)                   # 40 cells = 20 cm
    assert PM.build(raw).bridges.sum() == 0


def test_path_map_keeps_every_raw_line_cell():
    raw = blank()
    hline(raw, 100, 20, 300)
    vline(raw, 150, 20, 100)                    # T junction
    raw[30:32, 350:353] = True                  # 3-cell speck beside nothing: must stay (not a single cell)
    r = PM.build(raw)
    assert (r.line | ~raw).all()                # raw implies line
    assert r.centre.sum() > 0 and not (r.centre & ~r.line).any()


def test_touching_short_piece_survives():
    raw = blank()
    hline(raw, 100, 20, 300)
    raw[103:108, 100:102] = True                # short stub on the line
    assert PM.build(raw).line[103:108, 100:102].all()


def test_single_cell_speck_dropped():
    raw = blank()
    hline(raw, 100, 20, 300)
    raw[20, 350] = True
    assert not PM.build(raw).line[20, 350]


def test_centre_line_reaches_the_ends():
    raw = blank()
    hline(raw, 100, 20, 300)
    c = PM.build(raw).centre
    xs = np.nonzero(c.any(axis=0))[0]
    assert xs.min() <= 23 and xs.max() >= 296


def test_cell_states_and_near():
    raw = blank()
    hline(raw, 100, 20, 150)
    hline(raw, 100, 170, 300)
    seen = np.zeros_like(raw)
    seen[60:140, 0:320] = True
    near = np.full(raw.shape, 9.0, np.float32)
    near[raw] = 0.4
    r = PM.build(raw, seen, near)
    assert r.state[0, 0] == PM.UNKNOWN and r.state[70, 10] == PM.EMPTY
    assert r.state[99, 50] == PM.LINE and (r.state[98:102, 160] == PM.BRIDGE).any()
    assert r.near[99, 50] == np.float32(0.4) and (r.near[r.bridges] == PM.NEVER).all()


def test_empty_map():
    r = PM.build(blank())
    assert not r.line.any() and not r.bridges.any()
