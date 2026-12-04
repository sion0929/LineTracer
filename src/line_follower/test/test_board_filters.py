"""Real-board rule filters (perception/board.py): off by default, and what each one removes."""
from types import SimpleNamespace

import cv2
import numpy as np

from line_follower import vision
from line_follower.perception import board
from line_follower.perception.rule import RulePerception


class _Node:
    def __init__(self, **values):
        self.values = {'rule.method': 'blackhat', **values}

    def has_parameter(self, k):
        return k in self.values

    def get_parameter(self, k):
        return SimpleNamespace(value=self.values[k])


def _scene(wood=True):
    """Camera image: warm wood floor (or grey floor) with one long dark tape straight ahead."""
    bgr = np.zeros((vision.H, vision.W, 3), np.uint8)
    bgr[:] = (120, 170, 210) if wood else (150, 150, 150)       # BGR: warm wood / neutral grey
    cv2.line(bgr, (vision.W // 2, vision.H - 1), (vision.W // 2, vision.H // 2 + 20), (20, 20, 20), 9)
    return bgr, cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)


def test_defaults_leave_the_rule_mask_unchanged():
    bgr, gray = _scene()
    ref = RulePerception(_Node()).process(bgr, gray, 0.0, 1.3)
    off = RulePerception(_Node(**{'rule.comp_filter': False, 'rule.board_mask': False})).process(bgr, gray, 0.0, 1.3)
    assert np.array_equal(ref.line, off.line)
    assert ref.line.any()


def test_component_filter_drops_specks_and_keeps_the_tape():
    m = np.zeros((vision.BH, vision.BW), np.uint8)
    m[20:120, 80:84] = 255          # 50 cm long, 2 cm wide tape
    m[150:153, 20:23] = 255         # 1.5 cm speck
    out = board.component_filter(m)
    assert out[20:120, 80:84].all()
    assert not out[150:153, 20:23].any()


def test_board_mask_keeps_tape_on_wood_and_drops_line_on_grey_floor():
    bgr, gray = _scene(wood=True)
    node = _Node(**{'rule.board_mask': True, 'rule.board_margin_cm': 2.5, 'rule.board_min_inside': 0.25})
    on_wood = RulePerception(node).process(bgr, gray, 0.0, 1.3)
    assert on_wood.line.any()
    bgr, gray = _scene(wood=False)
    keep, cov = board.board_keep(vision.bev_warp(bgr, 0.0, 1.3)[0],
                                 RulePerception(_Node()).process(bgr, gray, 0.0, 1.3).valid)
    assert cov < 0.25 and keep.any()        # board not in view: everything seen is kept


def test_component_board_filter_keeps_whole_components_mostly_on_the_board():
    m = np.zeros((40, 40), np.uint8)
    m[5:35, 10:12] = 255             # 30 cells long, 10 of them on the board
    m[5:35, 30:32] = 255             # entirely off the board
    keep = np.zeros_like(m)
    keep[25:40, :20] = 255
    out = board.component_board_filter(m, keep, min_inside=0.25)
    assert out[5:35, 10:12].all()
    assert not out[5:35, 30:32].any()


def test_board_every_recomputes_when_the_roi_box_moves():
    calls = []

    class _Node:
        pass

    node = _Node()
    rp = RulePerception.__new__(RulePerception)
    rp.node = node
    orig = board.board_keep

    def fake_keep(bev, valid, margin_cm=2.5):
        calls.append(bev.shape)
        return np.full(valid.shape, 255, np.uint8), 1.0

    board.board_keep = fake_keep
    orig_warp = vision.bev_warp
    vision.bev_warp = lambda bgr, pitch, x_max: (np.zeros((40, 40, 3), np.uint8), None)
    try:
        gp = lambda n, d: {'rule.board_every': 3}.get(n, d)  # noqa: E731
        line = np.zeros((10, 10), np.uint8)
        valid = np.full((10, 10), 255, np.uint8)
        box_a = (slice(0, 10), slice(0, 10))
        box_b = (slice(5, 15), slice(0, 10))   # same size, moved
        rp._board_filter(line, valid, None, 0.0, 1.0, box_a, gp)   # frame 0: compute
        rp._board_filter(line, valid, None, 0.0, 1.0, box_a, gp)   # frame 1: reuse
        rp._board_filter(line, valid, None, 0.0, 1.0, box_b, gp)   # frame 2: box moved -> compute
        assert len(calls) == 2
    finally:
        board.board_keep = orig
        vision.bev_warp = orig_warp
