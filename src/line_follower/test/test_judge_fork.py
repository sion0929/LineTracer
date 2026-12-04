"""judge:fork_deadend (proposal, off by default): fork branch choice on drawn maps.

The robot drives +x along y = 0 to a fork at (0.5, 0): the route turns +y (0.8 m), the decoy
continues +x for 0.4 m and ends.  All options are off by default; with no token the path must be
left exactly as it was.
"""
import math

import numpy as np
import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.planning.judge import JudgePlanner  # noqa: E402


class Node(Frames):
    def __init__(self):
        self.map = LineMap()
        self.pose = (0.0, 0.0, 0.0)
        self.travel = 5.0
        self.path, self.path_end, self.t_point = [], 'open', None

    def has_parameter(self, name):
        return False


def cell(x, y):
    return int(round(y / RES)) + C0, int(round(x / RES)) + C0


def draw(m, x0, y0, x1, y1, w=0.02):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / (RES / 2)) + 1
    r = int(w / 2 / RES)
    for t in np.linspace(0, 1, n):
        i, j = cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        m.grid[i - r:i + r + 1, j - r:j + r + 1] = 255


def see(m, x0, x1, y0, y1):
    i0, j0 = cell(x0, y0)
    i1, j1 = cell(x1, y1)
    m.seen[min(i0, i1):max(i0, i1) + 1, min(j0, j1):max(j0, j1) + 1] = 255


def fork_node(path_on_decoy=True):
    node = Node()
    m = node.map
    see(m, -0.2, 1.2, -0.6, 1.2)
    draw(m, 0.0, 0.0, 0.5, 0.0)          # approach
    draw(m, 0.5, 0.0, 0.5, 0.8)          # route: left turn, long
    draw(m, 0.5, 0.0, 0.9, 0.0)          # decoy: straight, 0.4 m then bare end
    if path_on_decoy:
        node.path = [(x, 0.0) for x in np.arange(0.02, 0.86, 0.02)]
    else:
        node.path = ([(x, 0.0) for x in np.arange(0.02, 0.50, 0.02)] +
                     [(0.5, y) for y in np.arange(0.02, 0.80, 0.02)])
    return node


def test_option_off_leaves_decoy_path_untouched():
    node = fork_node()
    before = list(node.path)
    j = JudgePlanner(node)
    assert j._fork_guard() is False
    assert node.path == before


def test_fork_deadend_takes_the_long_turn():
    node = fork_node()
    j = JudgePlanner(node, off='fork_deadend')
    assert j._fork_guard() is True
    assert j.n_fork_deadend == 1
    p = np.asarray(node.path, float)
    assert p[-1][1] > 0.15              # on the +y route, not the +x decoy
    assert abs(p[-1][0] - 0.5) < 0.08


def test_fork_deadend_keeps_a_path_already_on_the_long_branch():
    node = fork_node(path_on_decoy=False)
    before = list(node.path)
    j = JudgePlanner(node, off='fork_deadend')
    assert j._fork_guard() is False
    assert node.path == before


@pytest.mark.parametrize('token', ['fork_edge', 'fork_turn', 'end_extend'])
def test_other_stage1_tokens_are_not_in_this_build(token):
    with pytest.raises(ValueError):
        JudgePlanner(Node(), off=token)


def test_no_fork_no_change():
    node = Node()
    see(node.map, -0.2, 1.2, -0.6, 0.6)
    draw(node.map, 0.0, 0.0, 1.0, 0.0)
    node.path = [(x, 0.0) for x in np.arange(0.02, 0.86, 0.02)]
    before = list(node.path)
    j = JudgePlanner(node, off='fork_deadend')
    assert j._fork_guard() is False
    assert node.path == before
