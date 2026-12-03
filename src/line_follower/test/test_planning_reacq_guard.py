"""P-08 proposal: drop a re-acquired path that points back the way the robot came.

JudgePlanner.REACQ_MAX_TURN_DEG is None by default (fc4063af behaviour). The OFF test pins the
whole planner output on a synthetic map sequence with a sha256 of every path and local path;
the ON tests exercise a backward re-acquire (dropped), a forward re-acquire (kept) and a
U-turn the robot follows without losing the line (never dropped).
"""
import hashlib
import json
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
        self.pose = (-0.5, 0.0, 0.0)
        self.travel = 0.0
        self.path, self.path_end, self.t_point = [], 'open', None
        self.restorer = None
        self.controller = None
        self.last_observation = None
        self.params = {'restore_replace': False, 'relink_radius': 0.0, 'restore_mode': 'path',
                       'finish_min_dist': 10.0}

    def has_parameter(self, name):
        return False

    def get_parameter(self, name):
        class P:
            pass
        p = P()
        p.value = self.params[name]
        return p


def cell(x, y):
    return int(round(y / RES)) + C0, int(round(x / RES)) + C0


def draw(m, x0, y0, x1, y1, w=0.02):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / (RES / 2)) + 1
    r = int(w / 2 / RES)
    for t in np.linspace(0, 1, n):
        i, j = cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        m.grid[i - r:i + r + 1, j - r:j + r + 1] = 255


def draw_poly(m, pts, w=0.02):
    for a, b in zip(pts, pts[1:]):
        draw(m, a[0], a[1], b[0], b[1], w)


def see(m, x0, x1, y0, y1):
    i0, j0 = cell(x0, y0)
    i1, j1 = cell(x1, y1)
    m.seen[i0:i1 + 1, j0:j1 + 1] = 255


def straight_map():
    node = Node()
    see(node.map, -1.2, 3.0, -0.8, 0.8)
    draw(node.map, -1.0, 0.0, 3.0, 0.0)
    draw(node.map, 1.0, 0.0, 1.0, 0.5)
    return node


def short_open_map():
    """A committed path with the mapped line ending ~0.2 m ahead and resuming past X_NEAR:
    RulePlanner.replan_map takes its short-open fallback acquire (rule.py:132-135) while the
    path is still healthy. That is normal tracking, not a lost-path re-acquire."""
    node = Node()
    see(node.map, -0.5, 1.0, -0.3, 0.3)
    draw(node.map, 0.0, 0.0, 0.22, 0.0)
    draw(node.map, 0.36, 0.0, 0.9, 0.0)
    node.path = [(0.02 * i, 0.0) for i in range(10)]
    node.path_end = 'open'
    return node


class CountingPlanner(JudgePlanner):
    def __init__(self, node, off=''):
        self.n_acquire_calls = 0
        super().__init__(node, off)

    def acquire(self, x0=0.0):
        self.n_acquire_calls += 1
        return super().acquire(x0)


def test_default_is_off():
    assert JudgePlanner.REACQ_MAX_TURN_DEG is None


def test_off_planner_output_is_bit_identical_to_fc4063af():
    """Same synthetic sequence as the baseline generated from commit fc4063af (before the
    proposal): every node.path, path_end and local-path point hashes to the same value."""
    node = straight_map()
    j = JudgePlanner(node, off='noround')
    frames = []
    for k in range(50):
        if k == 20:
            node.path = []                                  # lost -> acquire
        if k == 35:
            node.pose = (0.2, 0.0, math.pi)                 # turned around -> backward re-acquire
        node.pose = (node.pose[0] + (0.0 if k in (20, 35) else 0.01), node.pose[1], node.pose[2])
        node.travel = 0.01 * k
        j.replan()
        p = [[round(float(a), 6), round(float(b), 6)] for a, b in node.path]
        loc = None
        if j.last_local is not None:
            loc = [[round(float(a), 6), round(float(b), 6), int(c), round(float(d), 6)]
                   for a, b, c, d in j.last_local['points']]
        frames.append([p, node.path_end, loc])
    blob = json.dumps(frames, sort_keys=True, separators=(',', ':'))
    assert hashlib.sha256(blob.encode()).hexdigest() == \
        '6228b97b51cad7fcc61265e44877dd561116df6c1fa94ee172c313e13c811a6d'
    assert j.n_reacq_drop == 0           # OFF never drops, but the events are recorded
    assert [round(d) for _, d in j.reacq_angles] == [0]      # k=20 lost while facing forward


def test_backward_reacquire_is_dropped_when_on():
    node = straight_map()
    j = JudgePlanner(node, off='noround')
    for k in range(25):
        node.pose = (node.pose[0] + 0.01, 0.0, 0.0)
        node.travel = 0.01 * k
        j.replan()
    assert node.path and abs(j.last_travel_heading) < 1e-6

    node.path = []
    node.pose = (0.2, 0.0, math.pi)                         # the robot spun around while lost
    j.REACQ_MAX_TURN_DEG = 120.0
    j.replan()
    assert node.path == [] and node.path_end == 'open'
    assert j.n_reacq_drop == 1
    assert j.reacq_last[0] and abs(j.reacq_last[1] - 180.0) < 1.0


def test_forward_reacquire_is_kept_when_on():
    node = straight_map()
    j = JudgePlanner(node, off='noround,reacq_max_turn_deg=120')
    for k in range(25):
        node.pose = (node.pose[0] + 0.01, 0.0, 0.0)
        node.travel = 0.01 * k
        j.replan()
    node.path = []                                          # lost, still facing forward
    j.replan()
    assert len(node.path) > 5 and j.n_reacq_drop == 0
    assert j.reacq_last[0] and j.reacq_last[1] < 30.0


def test_followed_u_turn_is_never_dropped_when_on():
    """A U-turn the robot follows with the line in view is a normal tracked path: the guard
    only runs on a re-acquire, so it must not drop it even though it ends up facing back."""
    pts = [(x, 0.0) for x in np.arange(0.0, 0.6, 0.02)]
    cx, cy, r = 0.6, 0.15, 0.15
    pts += [(cx + r * math.cos(a), cy + r * math.sin(a))
            for a in np.linspace(-math.pi / 2, math.pi / 2, 20)]
    pts += [(0.6 - 0.02 * i, 0.3) for i in range(1, 32)]
    node = Node()
    see(node.map, -0.3, 0.9, -0.2, 0.5)
    draw_poly(node.map, pts)
    j = JudgePlanner(node, off='noround,reacq_max_turn_deg=120')
    for k in range(1, 62, 3):
        node.pose = (pts[k][0], pts[k][1],
                     math.atan2(pts[k + 1][1] - pts[k][1], pts[k + 1][0] - pts[k][0]))
        node.travel = 0.02 * k
        j.replan()
        assert node.path, f'U-turn path dropped at frame {k}'
    assert j.n_reacq_drop == 0
    assert abs(j.last_travel_heading) > math.radians(90)    # it really did turn around


def test_short_open_fallback_acquire_is_not_a_reacquire():
    """RulePlanner's fallback acquire on a committed path (rule.py:132-135) is normal tracking:
    it must not count as a P-08 trigger or drop the path, even with A (120 deg) on."""
    node = short_open_map()
    j = CountingPlanner(node, off='noround,reacq_max_turn_deg=120')
    j.last_travel_heading = 0.0
    j.replan()
    assert j.n_acquire_calls >= 1          # the short-open fallback did call acquire
    assert j._reacquiring is False
    assert j.reacq_last[0] is False
    assert j.n_reacq_check == 0
    assert j.n_reacq_drop == 0
    assert node.path                     # never treated as a re-acquire to drop


def test_lost_path_acquire_is_still_a_reacquire():
    """With no committed path the same acquire is a genuine re-acquire and is judged."""
    node = straight_map()
    node.path = []
    j = CountingPlanner(node, off='noround,reacq_max_turn_deg=120')
    j.last_travel_heading = 0.0
    j.replan()
    assert j.n_acquire_calls >= 1
    assert j._reacquiring is True
    assert j.reacq_last[0] is True and j.reacq_last[1] is not None
    assert j.n_reacq_check == 1
    assert j.n_reacq_drop == 0            # facing forward again, so kept
    assert node.path


def test_drop_clears_a_t_point_accepted_in_the_same_replan():
    """If a re-acquire ends in a finish T and is then dropped, t_point must be cleared too.

    RulePlanner sets t_point in the same replan (rule.py:142-150); once set, replan_map
    returns immediately (rule.py:102), so a leftover t_point would freeze the planner with
    an empty path."""
    node = straight_map()
    j = JudgePlanner(node, off='noround,reacq_max_turn_deg=120')
    j.last_travel_heading = 0.0
    j._reacquiring = True
    backward = [(0.2 - 0.02 * i, 0.0) for i in range(10)]   # heading ~180 deg away
    node.path, node.path_end = backward, 't'
    node.t_point = backward[-1]
    j.t_streak, j.t_last = 3, backward[-1]
    j._reacq_guard()
    assert j.n_reacq_drop == 1
    assert node.path == [] and node.path_end == 'open'
    assert node.t_point is None
    assert j.t_streak == 0 and j.t_last is None
