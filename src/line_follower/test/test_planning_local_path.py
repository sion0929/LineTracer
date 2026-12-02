"""planning/local_path.py: point sources / confidence, predicted continuation, speed limit,
and JudgePlanner filling it after each replan."""
import math

import pytest

from line_follower.planning import local_path as lp


def straight(n=20, step=0.02):
    return [(i * step, 0.0) for i in range(n)]


def test_sources_and_confidence():
    path = straight()
    seen = lambda x, y: x < 0.2          # noqa: E731  line seen for the first 20 cm only
    out = lp.build(path, 'len', seen)
    srcs = [p[2] for p in out['points']]
    assert srcs[:10] == [lp.OBSERVED] * 10 and set(srcs[10:]) == {lp.MEMORY}
    assert {p[3] for p in out['points'][10:]} == {0.6}
    assert out['predicted'] == 0


def test_open_path_gets_a_predicted_continuation_with_falling_confidence():
    path = [(0.3 * math.sin(i * 0.02 / 0.3), 0.3 * (1 - math.cos(i * 0.02 / 0.3))) for i in range(20)]
    out = lp.build(path, 'open', lambda x, y: True, predict_len=0.2)
    pred = out['points'][len(path):]
    assert out['predicted'] == len(pred) == 10
    assert pred[0][3] > pred[-1][3] and all(p[2] == lp.MEMORY for p in pred)
    # it keeps turning the way the path turned (left, radius 0.3 m)
    r = [math.hypot(x, y - 0.3) for x, y, _, _ in pred]
    assert max(abs(v - 0.3) for v in r) < 0.03


def test_speed_limit_free_and_short_open_path():
    free = lp.build(straight(40), 'len', lambda x, y: True)['speed_limit']
    short = lp.build(straight(6), 'open', lambda x, y: True)['speed_limit']
    assert free == 0.25 and short < 0.15


def test_curvature_limit_ignores_uneven_spacing_and_sees_a_real_corner():
    # straight path whose last points jump (a bridged gap): no curvature limit
    path = [(0.02 * i, 0.0) for i in range(30)] + [(0.62, 0.001), (0.87, 0.003), (0.89, 0.003)]
    assert lp.build(path, 'len', lambda x, y: True)['speed_limit'] == 0.25
    # a 90 deg corner with a 5 cm radius 0.3 m ahead: limited to about sqrt(0.25 * 0.05)
    arc = [(0.3 + 0.05 * math.sin(a), 0.05 - 0.05 * math.cos(a)) for a in [i * math.pi / 2 / 8 for i in range(9)]]
    path = [(0.02 * i, 0.0) for i in range(15)] + arc + [(0.35, 0.05 + 0.02 * i) for i in range(1, 20)]
    v = lp.build(path, 'len', lambda x, y: True)['speed_limit']
    assert 0.08 < v < 0.16


def test_mode_vision_or_memory():
    path = straight()
    assert lp.mode(lp.build(path, 'len', lambda x, y: True)) == lp.VISION_TRACKING
    assert lp.mode(lp.build(path, 'len', lambda x, y: x < 0.1)) == lp.MEMORY_TRACKING


def test_judge_fills_the_local_path_after_replan():
    pytest.importorskip('cv2')
    from line_follower.line_map import C0, RES, LineMap
    from line_follower.node_core import Frames
    from line_follower.planning.judge import JudgePlanner

    class Node(Frames):
        def __init__(self):
            self.map = LineMap()
            self.pose = (0.0, 0.0, 0.0)
            self.travel = 2.0
            self.path, self.path_end, self.t_point = [], 'open', None
            self.restorer = None
            self.controller = None
            self.last_observation = None
            self.logger = type('L', (), {'info': lambda *a: None})()
            self.params = {'restore_replace': False, 'relink_radius': 0.0, 'restore_mode': 'path',
                           'finish_min_dist': 10.0}

        def has_parameter(self, name):
            return False

        def get_logger(self):
            return self.logger

        def get_parameter(self, name):
            class P:
                pass
            p = P()
            p.value = self.params[name]
            return p

    node = Node()
    m = node.map
    m.grid[C0 - 2:C0 + 3, C0:C0 + int(1.0 / RES)] = 255      # a straight line along +x
    m.seen[C0 - 120:C0 + 121, C0 - 40:C0 + int(1.0 / RES)] = 255
    j = JudgePlanner(node, off='noround')
    j.replan()
    loc = j.last_local
    assert loc is not None and len(loc['points']) >= len(node.path) > 10
    assert all(p[2] == lp.OBSERVED for p in loc['points'][:len(node.path) - 2])
    assert lp.mode(loc) == lp.VISION_TRACKING


def test_prediction_only_into_ground_not_seen():
    """The predicted continuation goes on through unseen ground, but stops at the first point the
    camera has seen empty (a real end / gap perception already observed)."""
    path = straight(20)                          # ends at x = 0.38, heading +x
    free = lp.build(path, 'open', lambda x, y: True, predict_len=0.2)
    assert free['predicted'] == 10 and not free['cut']
    wall = lp.build(path, 'open', lambda x, y: True, predict_len=0.2,
                    seen_empty=lambda x, y: x > 0.45)          # seen empty from 7 cm past the end
    assert 0 < wall['predicted'] < 10 and wall['cut']
    assert all(p[0] <= 0.45 for p in wall['points'])
    none = lp.build(path, 'open', lambda x, y: True, predict_len=0.2, seen_empty=lambda x, y: True)
    assert none['predicted'] == 0 and none['cut']


def _judge_on(lines, seen_until):
    """JudgePlanner on a synthetic map: line cells on the given x ranges (y = 0), ground seen
    up to x = seen_until plus beyond the first gap where `seen_until` is a tuple (x0, x1)."""
    from line_follower.line_map import C0, RES, LineMap
    from line_follower.node_core import Frames
    from line_follower.planning.judge import JudgePlanner

    class Node(Frames):
        def __init__(self):
            self.map = LineMap()
            self.pose = (0.0, 0.0, 0.0)
            self.travel = 2.0
            self.path, self.path_end, self.t_point = [], 'open', None
            self.restorer = None
            self.controller = None
            self.last_observation = None
            self.logger = type('L', (), {'info': lambda *a: None})()
            self.params = {'restore_replace': False, 'relink_radius': 0.0, 'restore_mode': 'path',
                           'finish_min_dist': 10.0}

        def has_parameter(self, name):
            return False

        def get_logger(self):
            return self.logger

        def get_parameter(self, name):
            class P:
                pass
            p = P()
            p.value = self.params[name]
            return p

    node = Node()
    m = node.map
    j = lambda x: C0 + int(round(x / RES))      # noqa: E731
    for x0, x1 in lines:
        m.grid[C0 - 2:C0 + 3, j(x0):j(x1)] = 255
    for x0, x1 in seen_until:
        m.seen[C0 - 120:C0 + 121, j(x0):j(x1)] = 255
    planner = JudgePlanner(node, off='noround')
    planner.replan()
    return node, planner


def test_link_across_ground_never_seen():
    pytest.importorskip('cv2')
    # line 0-0.5 m, nothing seen 0.5-0.8 m (blind / past a crest), line again 0.8-1.4 m
    node, pl = _judge_on([(0.0, 0.5), (0.8, 1.4)], [(-0.2, 0.5), (0.8, 1.4)])
    assert pl.n_link == 1 and max(x for x, _ in node.path) > 1.2


def test_no_link_across_ground_seen_empty():
    pytest.importorskip('cv2')
    # same, but the 0.5-0.8 m stretch was seen and holds no line: a real end / gap
    node, pl = _judge_on([(0.0, 0.5), (0.8, 1.4)], [(-0.2, 1.4)])
    assert pl.n_link == 0 and max(x for x, _ in node.path) < 0.6
