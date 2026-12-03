"""2.6 seam guard: the 13.10 s PP_official_r3 kink must not be stored in the path.

The kink appears when RulePlanner re-anchors the lock at snap(lock[-1], 3 cm) and the lock
end sits in a small map gap: the snap jumps aside, the trace starts there and the stored path
head turns sideways/backwards. prune() measures the axle along the path, so that seam freezes
the whole path and the finish T is never reached (experiments/j_conf8/NOTES.md). These tests
pin the exact recorded head and synthetic cone / bridge joins.
"""
import copy
import math
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.planning import make_planner  # noqa: E402
from line_follower.planning.judge import JudgePlanner  # noqa: E402

DEFAULTS = {'relink_radius': 0.03, 'restore_mode': 'path', 'restore_replace': False,
            'finish_min_dist': 14.0, 'v_max': 0.25, 'v_min': 0.06,
            'a_lat': 0.25, 'a_dec': 0.3, 'restore_trigger': 0.3}


class Ctl:
    def confirm_finish(self, path, observation):
        return None


class Node(Frames):
    def __init__(self, mapping=None, pose=(0.0, 0.0, 0.0), travel=5.0, params=None):
        self.map = mapping if mapping is not None else LineMap()
        self.pose = pose
        self.travel = travel
        self.path, self.path_end, self.t_point = [], 'open', None
        self.n_restored = 0
        self.last_observation = self.restorer = None
        self.controller = Ctl()
        self._params = dict(params or {})

    def has_parameter(self, name):
        return name in self._params

    def get_parameter(self, name):
        if name in self._params:
            return SimpleNamespace(value=self._params[name])
        if name in DEFAULTS:
            return SimpleNamespace(value=DEFAULTS[name])
        raise KeyError(name)

    def get_clock(self):
        raise RuntimeError('no clock in this test node')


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



def planner_node(flag):
    node = Node(LineMap(), pose=(0.0, 0.0, 0.0), params={})
    node.planner = make_planner(flag, node)
    return node, node.planner


# ---- the exact recorded head -------------------------------------------------------------
KINK = [(2.978, 0.713), (2.986, 0.707), (2.974, 0.812), (2.974, 0.831), (2.975, 0.851)]


def test_exact_1310_seam_is_removed():
    _, j = planner_node('judge:conf,cone')
    out = j._clean_leading_kink(KINK)
    assert (2.986, 0.707) not in out
    assert out[0] == pytest.approx(KINK[0])
    assert out[1] == pytest.approx((2.974, 0.812))
    for a, b, c in zip(out, out[1:], out[2:]):
        assert (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) >= 0.0


def test_off_keeps_the_recorded_head_bit_identically():
    _, j = planner_node('judge')
    assert j.USE_CONF is False
    assert j._clean_leading_kink(KINK) == KINK


def test_leading_kink_cleanup_never_eats_a_real_corner_past_the_head():
    _, j = planner_node('judge:conf,cone')
    # 0.3 m straight, then a real 90 deg corner: the corner point must stay
    p = [(0.0, 0.02 * k) for k in range(16)] + [(0.02 * k, 0.30) for k in range(1, 8)]
    out = j._clean_leading_kink(p)
    assert (0.0, 0.30) in out
    assert len(out) == len(p)


def test_replan_does_not_store_the_seam():
    """Robot heading +y on the official segment; the stored head is the frozen one. After one
    replan the seam is gone and the path start is not behind the axle."""
    m = LineMap()
    see(m, 2.90, 3.10, 0.55, 1.10)
    draw(m, 2.978, 0.60, 2.978, 0.98)
    node = Node(m, pose=(2.978, 0.700, math.pi / 2), travel=5.0)
    node.path = [tuple(q) for q in KINK] + [(2.975, 0.870), (2.975, 0.890)]
    node.path_end = 'open'
    j = make_planner('judge:conf,cone', node)
    node.planner = j
    j.replan()
    path = node.path
    assert (2.986, 0.707) not in path
    for a, b, c in zip(path, path[1:], path[2:]):
        v1 = (b[0] - a[0], b[1] - a[1])
        v2 = (c[0] - b[0], c[1] - b[1])
        assert v1[0] * v2[0] + v1[1] * v2[1] >= 0.0
    fx = node.to_robot(*path[0])[0]
    assert fx >= -0.05


# ---- synthetic cone / bridge joins -------------------------------------------------------
def test_cone_join_drops_sideways_backward_and_near_duplicate_points():
    _, j = planner_node('judge:conf,cone')
    pts = [(0.0, 0.0), (0.0, 0.02)]
    h = math.pi / 2                                   # path end heading +y
    appended = [(0.030, -0.010),                        # backwards (dot < 0)
                (0.0, 0.021),                           # near duplicate of the end
                (0.0, 0.04), (0.0, 0.06)]               # the real continuation
    out = j._clean_join(pts, appended, h)
    assert np.allclose(out, [(0.0, 0.04), (0.0, 0.06)])


def test_bridge_join_drops_a_sideways_seam():
    _, j = planner_node('judge:conf,bridge')
    pts = [(0.0, 0.0), (0.0, 0.02), (0.0, 0.04)]
    h = math.pi / 2
    appended = [(0.04, -0.02), (0.04, 0.06), (0.04, 0.08)]    # first segment >90 deg off +y
    out = j._clean_join(pts, appended, h)
    assert (0.04, -0.02) not in out
    assert np.allclose(out, [(0.04, 0.06), (0.04, 0.08)])
    # a near duplicate of the joint is dropped, the continuation is kept
    out2 = j._clean_join(pts, [(0.0, 0.045), (0.04, 0.06)], h)
    assert np.allclose(out2, [(0.04, 0.06)])


def test_off_join_is_bit_identical():
    _, j = planner_node('judge')
    appended = [(0.030, -0.010), (0.0, 0.021), (0.0, 0.04)]
    assert j._clean_join([(0.0, 0.0), (0.0, 0.02)], appended, math.pi / 2) == appended


# ---- flag string (real node mechanism, node_core not touched) ----------------------------
def test_planner_flag_string_switches_conf_sub_options():
    _, off = planner_node('judge')
    assert off.USE_CONF is False
    _, cone = planner_node('judge:conf,cone')
    assert cone.USE_CONF and cone.CONF_CONE
    assert not (cone.CONF_BRIDGE or cone.CONF_BRANCH or cone.CONF_FREEZE or cone.CONF_LOCAL)
    _, bridge = planner_node('judge:conf,bridge')
    assert bridge.USE_CONF and bridge.CONF_BRIDGE and not bridge.CONF_CONE
    _, all_on = planner_node('judge:conf,freeze,cone,branch,bridge,local')
    assert all(getattr(all_on, n) for n in ('CONF_FREEZE', 'CONF_CONE', 'CONF_BRANCH',
                                            'CONF_BRIDGE', 'CONF_LOCAL'))
    _, legacy = planner_node('judge:bridge')          # old whole-path bridge, not 2.6 (나)
    assert legacy.USE_CONF is False and legacy.BRIDGE_ON is True


CONF_ATTRS = ('CONF_FREEZE', 'CONF_CONE', 'CONF_BRANCH', 'CONF_BRIDGE', 'CONF_LOCAL')


@pytest.mark.parametrize('tok,off_attr', [
    ('nofreeze', 'CONF_FREEZE'),
    ('nocone', 'CONF_CONE'),
    ('nobranch', 'CONF_BRANCH'),
    ('nobridge', 'CONF_BRIDGE'),
    ('nolocal', 'CONF_LOCAL'),
])
def test_conf_negative_flag_turns_off_only_the_named_behaviour(tok, off_attr):
    _, j = planner_node('judge:conf,' + tok)
    assert j.USE_CONF is True
    for name in CONF_ATTRS:
        assert getattr(j, name) == (name != off_attr)


def test_conf_mixed_pos_and_neg_applies_positives_then_negatives():
    _, j = planner_node('judge:conf,cone,nobranch,nofreeze')
    assert j.USE_CONF is True
    assert j.CONF_CONE is True
    assert j.CONF_BRANCH is False and j.CONF_FREEZE is False
    assert j.CONF_BRIDGE is False and j.CONF_LOCAL is False
    _, all_but_local = planner_node('judge:conf,cone,bridge,branch,freeze,local,nolocal')
    assert all(getattr(all_but_local, n) for n in CONF_ATTRS if n != 'CONF_LOCAL')
    assert all_but_local.CONF_LOCAL is False


# ---- (라) freeze guard: two points left behind the axle ------------------------------------
def test_freeze_guard_clears_two_points_both_behind():
    node, j = planner_node('judge:conf,freeze')
    node.path = [(-0.10, 0.0), (-0.05, 0.0)]
    j._freeze_guard_pre()
    assert node.path == []
    assert node.path_end == 'open'


def test_freeze_guard_clears_when_popping_leaves_two_behind():
    node, j = planner_node('judge:conf,freeze')
    node.path = [(-0.15, 0.0), (-0.10, 0.0), (-0.05, 0.0)]
    j._freeze_guard_pre()
    assert node.path == []
    assert node.path_end == 'open'


def test_freeze_guard_off_keeps_two_points_behind_unchanged():
    node, j = planner_node('judge')
    node.path = [(-0.10, 0.0), (-0.05, 0.0)]
    j._freeze_guard_pre()
    assert node.path == [(-0.10, 0.0), (-0.05, 0.0)]
