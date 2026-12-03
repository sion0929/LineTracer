"""judge:conf,fixlinks (integration_021/fix_links): GT-free bad-join filter.

The flag is off by default and the OFF path is bit-identical (the new code only runs when
FIX_LINKS is set).  Tests pin the two GT-free rules: reject a confidence bridge longer than
FIX_BRIDGE_MAX, and drop a short off-map excursion a trace/anchor leaves in the stored path.
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.planning import make_planner  # noqa: E402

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


def planner_node(flag, mapping=None):
    node = Node(mapping if mapping is not None else LineMap(), pose=(0.0, 0.0, 0.0))
    node.planner = make_planner(flag, node)
    return node, node.planner


def test_flag_defaults_off_and_only_fixlinks_sets_it():
    _, j = planner_node('judge')
    assert j.FIX_LINKS is False
    _, j = planner_node('judge:conf,cone')
    assert j.FIX_LINKS is False
    _, j = planner_node('judge:conf,cone,fixlinks')
    assert j.FIX_LINKS is True


def test_off_drop_offline_returns_the_input():
    m = LineMap()
    draw(m, -0.05, 0.0, 1.0, 0.0)
    _, j = planner_node('judge:conf,cone', m)
    path = [(0.0, 0.0), (0.02, 0.0), (0.04, 0.05), (0.06, 0.05), (0.08, 0.05),
            (0.10, 0.0), (0.30, 0.0)]
    assert j._drop_offline(path) == path


def test_on_drops_a_short_middle_excursion_and_keeps_the_support():
    m = LineMap()
    draw(m, -0.05, 0.0, 1.0, 0.0)
    _, j = planner_node('judge:conf,cone,fixlinks', m)
    path = [(0.0, 0.0), (0.02, 0.0), (0.04, 0.0)]
    path += [(0.05 * k, 0.05) for k in range(0, 4)]          # off the line by 5 cm
    path += [(x, 0.0) for x in (0.12, 0.22, 0.32, 0.42)]
    out = j._drop_offline(path)
    assert len(out) == len(path) - 4
    assert not any(abs(y - 0.05) < 1e-9 for _, y in out)
    assert out[0] == pytest.approx(path[0]) and out[-1] == pytest.approx(path[-1])


def test_on_keeps_a_long_off_line_run():
    m = LineMap()
    draw(m, -0.05, 0.0, 1.0, 0.0)
    _, j = planner_node('judge:conf,cone,fixlinks', m)
    path = [(0.0, 0.0), (0.02, 0.0)]
    path += [(0.02 * k, 0.05) for k in range(1, 13)]         # 12 points > FIX_OFF_RUN
    path += [(0.30, 0.0), (0.40, 0.0)]
    assert len(j._drop_offline(path)) == len(path)


def test_on_keeps_the_path_tail():
    m = LineMap()
    draw(m, -0.05, 0.0, 1.0, 0.0)
    _, j = planner_node('judge:conf,cone,fixlinks', m)
    path = [(0.0, 0.0), (0.10, 0.0), (0.20, 0.0), (0.30, 0.0),
            (0.32, 0.05), (0.34, 0.05), (0.36, 0.05)]
    assert len(j._drop_offline(path)) == len(path)


def _bridge_map():
    m = LineMap()
    draw(m, -0.05, 0.0, 0.06, 0.0)          # the short committed path
    draw(m, 0.30, 0.0, 0.60, 0.0)           # the line 26 cm past its end
    return m


def test_on_rejects_a_confidence_bridge_longer_than_the_limit():
    node, j = planner_node('judge:conf,bridge,fixlinks', _bridge_map())
    node.path = [(0.0, 0.0), (0.02, 0.0), (0.04, 0.0)]
    node.path_end = 'open'
    assert j._conf_bridge() is False
    assert len(node.path) == 3 and j.n_conf_bridge == 0


def test_off_still_bridges_the_same_26_cm_gap():
    node, j = planner_node('judge:conf,bridge', _bridge_map())
    node.path = [(0.0, 0.0), (0.02, 0.0), (0.04, 0.0)]
    node.path_end = 'open'
    assert j._conf_bridge() is True
    assert len(node.path) > 3 and j.n_conf_bridge == 1
