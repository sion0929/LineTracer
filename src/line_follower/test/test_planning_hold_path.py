"""P-10 + P-28 proposal: hold the last local path briefly, then send an explicit empty path.

JudgePlanner.HOLD_LAST_PATH_S is None by default (fc4063af: the planner stays silent when the
path has < 2 points). ON, the last LocalPath is re-sent with its original header stamp for at
most HOLD_LAST_PATH_S seconds (age keeps growing, no fake freshness), then an empty LocalPath
(zero points, fresh header) is published.
"""
import math

import numpy as np
import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.planning.judge import JudgePlanner  # noqa: E402


class Clock:
    def __init__(self):
        self.nanoseconds = 0

    def now(self):
        return self

    def advance(self, s):
        self.nanoseconds += int(round(s * 1e9))


class Node(Frames):
    def __init__(self):
        self.map = LineMap()
        self.pose = (0.0, 0.0, 0.0)
        self.travel = 2.0
        self.path, self.path_end, self.t_point = [], 'open', None
        self.restorer = None
        self.controller = None
        self.last_observation = None
        self.clock = Clock()
        self.params = {'restore_replace': False, 'relink_radius': 0.0, 'restore_mode': 'path',
                       'finish_min_dist': 10.0, 'v_max': 0.25, 'v_min': 0.06,
                       'a_lat': 0.25, 'a_dec': 0.3}

    def has_parameter(self, name):
        return False

    def get_parameter(self, name):
        class P:
            pass
        p = P()
        p.value = self.params[name]
        return p

    def get_clock(self):
        return self.clock


def cell(x, y):
    return int(round(y / RES)) + C0, int(round(x / RES)) + C0


def straight_node():
    node = Node()
    m = node.map
    i0, j0 = cell(-0.2, -0.5)
    i1, j1 = cell(1.2, 0.5)
    m.seen[i0:i1 + 1, j0:j1 + 1] = 255
    m.grid[C0 - 2:C0 + 3, C0:C0 + int(1.0 / RES)] = 255
    return node


def test_default_is_off():
    assert JudgePlanner.HOLD_LAST_PATH_S is None


def test_off_stays_silent_like_fc4063af():
    node = straight_node()
    j = JudgePlanner(node, off='noround')
    j.replan()
    assert j.local_pub_kind == 'normal'
    node.path = []
    j.publish_local_path()
    assert j.local_pub_kind == 'off' and j.last_local is None


def test_on_does_not_change_normal_frames():
    a, b = straight_node(), straight_node()
    ja = JudgePlanner(a, off='noround')
    jb = JudgePlanner(b, off='noround,hold_last_path_s=2.0')
    ja.replan()
    jb.replan()
    assert ja.local_pub_kind == jb.local_pub_kind == 'normal'
    assert ja.local_pub_stamp == jb.local_pub_stamp == 0.0
    assert [round(q, 6) for q in ja.last_local['points'][0]] == \
        [round(q, 6) for q in jb.last_local['points'][0]]
    assert len(ja.last_local['points']) == len(jb.last_local['points'])
    assert ja.last_local['speed_limit'] == jb.last_local['speed_limit']


def test_hold_keeps_the_original_stamp():
    node = straight_node()
    j = JudgePlanner(node, off='noround,hold_last_path_s=2.0')
    j.replan()
    t0 = j.local_pub_stamp
    n0 = j.local_pub_n
    held = list(j.last_local['points'])
    node.path = []
    for dt in (0.2, 0.9, 1.6, 2.0):
        node.clock.nanoseconds = int(round((t0 + dt) * 1e9))
        j.publish_local_path()
        assert j.local_pub_kind == 'hold'
        assert j.local_pub_stamp == t0                 # never re-stamped
        assert abs(j.local_pub_age - dt) < 1e-9
        assert j.last_local['points'] == held
        assert j.local_pub_n == n0


def test_empty_path_after_the_hold_window():
    node = straight_node()
    j = JudgePlanner(node, off='noround,hold_last_path_s=2.0')
    j.replan()
    node.path = []
    node.clock.nanoseconds = int(round(2.0 * 1e9))
    j.publish_local_path()
    assert j.local_pub_kind == 'hold'
    node.clock.nanoseconds = int(round(2.5 * 1e9))
    j.publish_local_path()
    assert j.local_pub_kind == 'empty'
    assert j.local_pub_n == 0 and j.last_local is None
    assert abs(j.local_pub_stamp - 2.5) < 1e-9


def test_on_publishes_an_explicit_empty_path_without_a_previous_path():
    node = straight_node()
    j = JudgePlanner(node, off='noround,hold_last_path_s=2.0')
    j.publish_local_path()                             # no path ever built
    assert j.local_pub_kind == 'empty' and j.local_pub_n == 0


def test_hold_is_reset_when_a_new_path_arrives():
    node = straight_node()
    j = JudgePlanner(node, off='noround,hold_last_path_s=2.0')
    j.replan()
    node.path = []
    j.publish_local_path()
    assert j.local_pub_kind == 'hold'
    node.path = [(0.02 * i, 0.0) for i in range(20)]
    node.clock.advance(0.1)
    j.publish_local_path()
    assert j.local_pub_kind == 'normal' and abs(j.local_pub_age) < 1e-9


def test_local_valid_override_sets_the_valid_until_horizon(monkeypatch):
    """judge:local_valid=0.5 must move valid_until, not only the nominal replan period.

    The old code read the class constant JudgePlanner.LOCAL_VALID, so the parsed instance
    override never reached the message."""
    import sys
    import types

    class FakeDuration:
        def __init__(self, seconds=0.0):
            self.seconds = seconds

    class FakeTime:
        def __init__(self, s):
            self.s = s

        def __add__(self, other):
            return FakeTime(self.s + other.seconds)

        def to_msg(self):
            return self.s

    duration_mod = types.ModuleType('rclpy.duration')
    duration_mod.Duration = FakeDuration
    rclpy_mod = types.ModuleType('rclpy')
    rclpy_mod.__path__ = []
    monkeypatch.setitem(sys.modules, 'rclpy', rclpy_mod)
    monkeypatch.setitem(sys.modules, 'rclpy.duration', duration_mod)

    j0 = JudgePlanner(straight_node(), off='noround')
    assert j0._message_times(FakeTime(10.0))[1] == 10.3         # default LOCAL_VALID
    j1 = JudgePlanner(straight_node(), off='noround,local_valid=0.5')
    assert j1.LOCAL_VALID == 0.5
    stamp, valid = j1._message_times(FakeTime(10.0))
    assert stamp == 10.0 and valid == 10.5


def test_empty_path_carries_no_stop_request():
    """Speed is control's job: the explicit empty path sends the neutral v_max, not 0.0."""
    node = straight_node()
    node.params['v_max'] = 0.22
    j = JudgePlanner(node, off='noround,hold_last_path_s=2.0')
    sent = []
    j._publish_fields = lambda fields, *a, **k: sent.append(fields)
    j.publish_local_path()                             # no path ever built -> explicit empty path
    assert j.local_pub_kind == 'empty'
    assert sent[-1]['points'] == [] and sent[-1]['speed_limit'] == 0.22
