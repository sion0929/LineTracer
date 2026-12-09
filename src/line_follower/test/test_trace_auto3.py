"""'judge:auto3': direction-agnostic 3-way junction solver (works in BOTH forward and reverse).

Tests cover:
1. Side-branch 3-way where straight is a seen-empty dead-end -> turns RIGHT (forward) OR LEFT (reverse).
2. Side-branch 3-way where straight stops short at mat edge (unseen past tip) while side continues.
3. Side-branch 3-way where side is a dead-end and straight continues -> stays STRAIGHT.
4. Head-on T-junction where one arm is a short dead-end stub and the other continues -> takes live arm.
5. Real 10 cm finish-T bar still returns end='t'.
6. 4-way crossing (+) stays STRAIGHT.
7. Teardrop loop is not skipped early (left or right).
8. JudgePlanner(off='auto3') sets node.map.auto_3way, keeps 3-way turns in straight_through(),
   and rejects mutually exclusive 'right,auto3'.
"""
import math

import numpy as np
import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.planning.judge import JudgePlanner  # noqa: E402


def cell(x, y):
    return int(round(y / RES)) + C0, int(round(x / RES)) + C0


def draw(m, x0, y0, x1, y1, w=0.02, seen_pad=40):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / (RES / 2)) + 1
    r = int(w / 2 / RES)
    for t in np.linspace(0, 1, n):
        i, j = cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        m.grid[i - r:i + r + 1, j - r:j + r + 1] = 255
        if seen_pad > 0:
            m.seen[i - seen_pad:i + seen_pad + 1, j - seen_pad:j + seen_pad + 1] = 255


def test_auto3_turns_right_when_straight_is_dead_end():
    m = LineMap()
    draw(m, 0.0, 0.0, 0.72, 0.0)          # straight dead-end (22 cm past junction, seen-empty beyond)
    draw(m, 0.5, 0.0, 0.5, -1.0)          # real course turns right (-y)
    m.auto_3way = True
    pts, _ = m.trace(0.0, 0.0, 0.0, 1.2)
    assert pts[-1][1] < -0.3


def test_auto3_turns_left_when_straight_is_dead_end():
    m = LineMap()
    draw(m, 0.0, 0.0, 0.72, 0.0)          # straight dead-end (seen-empty beyond)
    draw(m, 0.5, 0.0, 0.5, +1.0)          # real course turns left (+y, reverse direction)
    m.auto_3way = True
    pts, _ = m.trace(0.0, 0.0, 0.0, 1.2)
    assert pts[-1][1] > 0.3


def test_auto3_turns_when_straight_ends_short_at_mat_edge():
    m = LineMap()
    draw(m, 0.0, 0.0, 0.72, 0.0, seen_pad=0)   # stops at x=0.72 with unseen beyond (off-mat)
    draw(m, 0.5, 0.0, 0.5, +1.0, seen_pad=0)   # side runs 1.0 m
    m.auto_3way = True
    pts, _ = m.trace(0.0, 0.0, 0.0, 1.2)
    assert pts[-1][1] > 0.3


def test_auto3_stays_straight_when_side_is_dead_end():
    m = LineMap()
    draw(m, 0.0, 0.0, 1.4, 0.0)           # real course continues straight
    draw(m, 0.5, 0.0, 0.5, +0.25)         # 25 cm side dead-end (seen-empty beyond)
    m.auto_3way = True
    pts, _ = m.trace(0.0, 0.0, 0.0, 1.2)
    assert abs(pts[-1][1]) < 0.05 and pts[-1][0] > 1.0


def test_auto3_head_on_t_follows_live_arm_instead_of_stopping():
    m = LineMap()
    draw(m, 0.0, 0.0, 0.5, 0.0)           # approach
    draw(m, 0.5, 0.0, 0.5, +1.0)          # live track going left (+y)
    draw(m, 0.5, 0.0, 0.5, -0.25)         # 25 cm dead-end stub going right (-y)
    m.auto_3way = True
    pts, end = m.trace(0.0, 0.0, 0.0, 1.2)
    assert end != 't' and pts[-1][1] > 0.3


def test_auto3_preserves_real_finish_t_bar():
    m = LineMap()
    draw(m, 0.0, 0.0, 0.5, 0.0)
    draw(m, 0.5, -0.10, 0.5, 0.10)        # official +-10 cm finish T bar
    m.auto_3way = True
    _, end = m.trace(0.0, 0.0, 0.0, 1.2)
    assert end == 't'


def test_auto3_crossing_stays_straight():
    m = LineMap()
    draw(m, 0.0, 0.0, 1.3, 0.0)
    draw(m, 0.5, -0.6, 0.5, 0.6)          # + crossing
    m.auto_3way = True
    pts, _ = m.trace(0.0, 0.0, 0.0, 1.2)
    assert abs(pts[-1][1]) < 0.05


def test_auto3_does_not_skip_teardrop_loop():
    m = LineMap()
    draw(m, 0.0, 0.0, 0.5, 0.0)
    draw(m, 0.5, 0.0, 0.5, 0.6)           # exit branch to the left
    r = 0.15
    cx, cy = 0.5, -r
    angs = np.linspace(math.pi / 2, -3 * math.pi / 2, 48)
    for a0, a1 in zip(angs[:-1], angs[1:]):
        draw(m, cx + r * math.cos(a0), cy + r * math.sin(a0),
             cx + r * math.cos(a1), cy + r * math.sin(a1))
    m.auto_3way = True
    pts, _ = m.trace(0.0, 0.0, 0.0, 0.85)
    assert min(y for _, y in pts) < -0.15


class Node(Frames):
    def __init__(self):
        self.map = LineMap()
        self.pose = (0.0, 0.0, 0.0)
        self.travel = 5.0
        self.path, self.path_end, self.t_point = [], 'open', None

    def has_parameter(self, name):
        return False


def test_judge_auto3_keeps_both_left_and_right_3way_turns():
    for sign in (+1.0, -1.0):
        node = Node()
        j = JudgePlanner(node, off='auto3')
        assert node.map.auto_3way is True and j.AUTO_3WAY is True
        draw(node.map, 0.0, 0.0, 0.72, 0.0)
        draw(node.map, 0.5, 0.0, 0.5, sign * 1.0)
        pts, _ = node.map.trace(0.0, 0.0, 0.0, 1.2)
        assert pts[-1][1] * sign > 0.3
        assert j.straight_through([tuple(p) for p in pts]) is False


def test_judge_rejects_both_right_and_auto3():
    with pytest.raises(ValueError):
        JudgePlanner(Node(), off='right,auto3')
