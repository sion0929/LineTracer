"""'judge:right': at a 3-way junction trace() takes the right branch; crossings stay straight.

Real field 2026-12-05 (bag claude_jetson_repair_3, 84-87 s): the line runs north, a branch leaves to
the right (the track) and the straight line curves left off the field. trace() took the straightest
branch and the robot drove off the field. The robot drives +x along y = 0 here.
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


def draw(m, x0, y0, x1, y1, w=0.02):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / (RES / 2)) + 1
    r = int(w / 2 / RES)
    for t in np.linspace(0, 1, n):
        i, j = cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        m.grid[i - r:i + r + 1, j - r:j + r + 1] = 255
        m.seen[i - 40:i + 41, j - 40:j + 41] = 255


def three_way(m, right_len=0.5):
    draw(m, 0.0, 0.0, 0.62, 0.0)                         # the line ahead
    draw(m, 0.5, 0.0, 0.5, -right_len)                   # branch to the right at x 0.5
    for a0, a1 in zip(np.linspace(0, math.pi / 2, 12)[:-1], np.linspace(0, math.pi / 2, 12)[1:]):
        # the straight line bends left (r 0.15) at x 0.62 and runs off to +y
        draw(m, 0.62 + 0.15 * math.sin(a0), 0.15 - 0.15 * math.cos(a0),
             0.62 + 0.15 * math.sin(a1), 0.15 - 0.15 * math.cos(a1))
    draw(m, 0.77, 0.15, 0.77, 0.6)


def end_y(m, right):
    m.prefer_right = right
    pts, _ = m.trace(0.0, 0.0, 0.0, 1.2)
    return pts[-1][1]


def test_three_way_takes_the_right_branch_only_when_asked():
    m = LineMap()
    three_way(m)
    assert end_y(m, False) > 0.2                         # old: straightest, then the left bend
    assert end_y(m, True) < -0.3                         # judge:right: down the right branch


def test_crossing_is_still_passed_straight():
    m = LineMap()
    draw(m, 0.0, 0.0, 1.2, 0.0)
    draw(m, 0.5, -0.5, 0.5, 0.5)                         # + crossing
    assert abs(end_y(m, True)) < 0.05


def test_short_stub_on_the_right_is_not_taken():
    m = LineMap()
    three_way(m, right_len=0.12)                         # 12 cm stub (finish-bar arm / map double)
    assert end_y(m, True) > 0.2


class Node(Frames):
    def __init__(self):
        self.map = LineMap()
        self.pose = (0.0, 0.0, 0.0)
        self.travel = 5.0
        self.path, self.path_end, self.t_point = [], 'open', None

    def has_parameter(self, name):
        return False


def test_judge_right_switch_sets_the_map_and_keeps_the_right_turn():
    node = Node()
    j = JudgePlanner(node, off='right')
    assert node.map.prefer_right is True and j.PREFER_RIGHT is True
    three_way(node.map)
    pts, _ = node.map.trace(0.0, 0.0, 0.0, 1.2)
    assert pts[-1][1] < -0.3
    assert j.straight_through([tuple(p) for p in pts]) is False   # the crossing rule keeps it
    assert JudgePlanner(Node()).PREFER_RIGHT is False               # plain 'judge': off
