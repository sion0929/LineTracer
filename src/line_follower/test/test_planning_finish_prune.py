"""JudgePlanner fixes from the 2026-12-05 real-robot bag (claude_jetson_repair_2).

* finish: a corner drawn twice 7 cm apart (odometry / perception offset) left a 9 + 13 cm bar
  beside the real line; it passed every finish check and the robot stopped for good after 2.74 m
  ('finish T accepted'). The line beside an arm end is now looked for up to 8 cm across.
* prune: after a corner the path still started 12-18 cm behind the axle (the segment test keeps
  points when the path's first segments run sideways); control turned round toward them.

The robot drives +x along y = 0. Cells are drawn straight into LineMap.grid / .seen.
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
    m.seen[i0:i1 + 1, j0:j1 + 1] = 255


def stem(xbar):
    return [(x, 0.0) for x in np.arange(0.0, xbar + 1e-9, 0.02)]


@pytest.fixture
def judge():
    node = Node()
    see(node.map, -0.2, 1.2, -0.6, 0.6)
    draw(node.map, 0.0, 0.0, 0.5, 0.0)
    return JudgePlanner(node), node


# bag claude_jetson_repair_2 t 38.45: /lf/map (1 cm) around the accepted 'finish' T at (0, 0), rows
# dy +0.20 (top) .. -0.35, columns dx -0.50 .. +0.30; '#' line, '.' seen, ' ' not seen.
REAL_ROWS = [
    '          .......................................................................',
    '            .....................................................................',
    '            .....................................................................',
    '              ...................................................................',
    '               ..................................................................',
    '                .................................................................',
    '                 ................................................................',
    '                   ..............................................................',
    '                    .............................................................',
    '                     ............................................................',
    '                      ...........................................................',
    '                        .........................................................',
    '                        .........................................................',
    '                          .......................................................',
    '                           ......................................................',
    '                            .....................................................',
    '                             ....................................................',
    '                              ...................................................',
    '                               .........................##.......................',
    '                                ...........######...##########...................',
    '                                  .......######################..................',
    '                                    ............###..##########..................',
    '                                     ...  ..................###..................',
    '                                          ...................#...................',
    '....                ...           ...........................#...................',
    '............................................................##...................',
    '...................#........................................###..................',
    '...............##.##..........################....#.........##...................',
    '.......#..#####............#..###.###############.###.......##...................',
    '..###.###........................................###........##...................',
    '###...#...........................................#.........##...................',
    '#...........................................................#....................',
    '..................................................##.............................',
    '.................................................###.............................',
    '....................................................##...........................',
    '...................................................###...........................',
    '...................................................#.##..........................',
    '.....................................................###.........................',
    '......................................................##.........................',
    '.....................................................####........................',
    '......................................................####.......................',
    '.......................................................##........................',
    '........................................................#........................',
    '.......................................................###.......................',
    '.......................................................####......................',
    '........................................................###......................',
    '........................................................####.....................',
    '........................................................####.....................',
    '.........................................................###.....................',
    '..........................................................#......................',
    '.........................................................####....................',
    '.........................................................####....................',
    '...........................................................###...................',
    '...........................................................###...................',
    '............................................................##...................',
    '...........................................................###...................',
]
REAL_PATH = [  # the path that ended in the accepted T (odom - (2.389, 0.589))
    (0.1081, -0.3053), (0.0972, -0.291), (0.0867, -0.2712), (0.0811, -0.2534), (0.0745, -0.2336),
    (0.0701, -0.2213), (0.0667, -0.2021), (0.0594, -0.1842), (0.0505, -0.1655), (0.0406, -0.1498),
    (0.0075, -0.1193), (0.0074, -0.0923), (0.0075, -0.0743), (-0.0003, 0.0003),
]
REAL_POSE = (0.1043, -0.2906, 1.867)   # travel 2.75 m


REAL_T = (2.389, 0.589)    # odom position of that T: the map cells keep their place on the 5 mm grid


def real_case_node():
    node = Node()
    node.pose, node.travel = (REAL_T[0] + REAL_POSE[0], REAL_T[1] + REAL_POSE[1], REAL_POSE[2]), 2.75
    for r, row in enumerate(REAL_ROWS):
        dy = 0.20 - 0.01 * r
        for c, ch in enumerate(row):
            if ch == ' ':
                continue
            dx = -0.50 + 0.01 * c
            # one 1 cm cell = 2 x 2 cells of 5 mm, placed where the planner's map had them
            # (the /lf/map cell edges fall 1 mm past these dx, dy)
            for ex in (0.001, 0.006):
                for ey in (0.001, 0.006):
                    i, j = cell(REAL_T[0] + dx + ex, REAL_T[1] + dy + ey)
                    node.map.seen[i, j] = 255
                    if ch == '#':
                        node.map.grid[i, j] = 255
    return node


def test_corner_drawn_twice_is_not_a_finish():
    """The real false finish: a 9 + 13 cm bar with the line it belongs to 7 cm back."""
    node = real_case_node()
    ok, why = JudgePlanner(node).finish_shape([(REAL_T[0] + x, REAL_T[1] + y) for x, y in REAL_PATH])
    assert not ok and why == 'line beside'             # T_BESIDE_LAT 0.05: (True, 'ok')


def test_plain_finish_bar_still_accepted(judge):
    j, node = judge
    draw(node.map, 0.5, -0.10, 0.5, 0.10)
    ok, why = j.finish_shape(stem(0.49))
    assert ok, why


def prune_node(path, pose=(0.0, 0.0, 0.0)):
    node = Node()
    node.pose = pose
    node.path = [tuple(p) for p in path]
    return JudgePlanner(node), node


MAN03_T45 = [(-0.169, 0.061)] * 6 + [            # bag man_03 t 45.36, robot frame: the first point
    (-0.153, 0.044), (-0.136, 0.030), (-0.118, 0.019), (-0.070, 0.001), (-0.050, 0.006),  # 6 times
    (-0.032, 0.012), (-0.013, 0.016), (0.006, 0.020)] + [(0.006 + 0.02 * k, 0.020) for k in range(1, 30)]


def test_prune_drops_passed_points_behind_repeated_first_point():
    """man_03 t 45.36: 6 copies of the first point stopped the segment test at once (0 <= 0), so a
    passed corner section 17 cm behind stayed and control turned round toward it."""
    j, node = prune_node(MAN03_T45)
    j.prune()
    assert node.path[0][0] > -0.03                     # old: (-0.169, 0.061) kept, nothing dropped
    assert len(node.path) >= 30


def test_prune_keeps_a_leg_that_starts_beside_and_behind():
    """man_08 t 61.45: overshot a left corner; the new leg starts behind-left and goes away from
    the robot. Its first point is the nearest: nothing is passed."""
    leg = [(-0.12 + 0.005 * k, 0.09 + 0.02 * k) for k in range(30)]
    j, node = prune_node(leg)
    j.prune()
    assert len(node.path) == 30


def test_prune_keeps_a_loop_that_comes_back_near_the_robot():
    """A loop: forward 0.3 m, round, back past the robot 3 cm aside. The nearest point inside the
    search window may be on the way back, but the points before it are ahead: keep them."""
    out = [(0.02 * k, 0.0) for k in range(16)]
    arc = [(0.30 + 0.15 * math.sin(a), 0.15 - 0.15 * math.cos(a)) for a in np.linspace(0.2, math.pi, 12)]
    back = [(0.30 - 0.02 * k, 0.03 + 0.0 * k) for k in range(1, 20)]
    j, node = prune_node(out + arc + back, pose=(0.10, 0.02, 0.0))   # nearest point: on the way back
    j.prune()
    assert node.path[0][1] == pytest.approx(0.0)       # still on the way out (passed 0-0.08 m dropped)
    assert len(node.path) >= len(out) + len(arc) + len(back) - 6
