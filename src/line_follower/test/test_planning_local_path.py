"""planning/local_path.py: point sources / confidence, predicted continuation, speed limit."""
import math

from line_follower.planning import local_path as lp


def straight(n=20, step=0.02):
    return [(i * step, 0.0) for i in range(n)]


def test_sources_and_confidence():
    path = straight()
    seen = lambda x, y: x < 0.2          # noqa: E731  line seen for the first 20 cm only
    out = lp.build(path, 'len', seen)
    srcs = [p[2] for p in out['points']]
    assert srcs[:10] == [lp.OBSERVED] * 10 and set(srcs[10:]) == {lp.MEMORY}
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


def test_speed_limit_on_detour_and_short_open_path():
    path = straight(40)
    free = lp.build(path, 'len', lambda x, y: True)['speed_limit']
    detour = lp.build(path, 'len', lambda x, y: True, detour_mask=[True] * 40)['speed_limit']
    short = lp.build(straight(6), 'open', lambda x, y: True)['speed_limit']
    assert free == 0.25 and detour == 0.15 and short < 0.15


def test_curvature_limit_ignores_uneven_spacing_and_sees_a_real_corner():
    # straight path whose last points jump (a bridged gap): no curvature limit
    path = [(0.02 * i, 0.0) for i in range(30)] + [(0.62, 0.001), (0.87, 0.003), (0.89, 0.003)]
    assert lp.build(path, 'len', lambda x, y: True)['speed_limit'] == 0.25
    # a 90 deg corner with a 5 cm radius 0.3 m ahead: limited to about sqrt(0.25 * 0.05)
    import math
    arc = [(0.3 + 0.05 * math.sin(a), 0.05 - 0.05 * math.cos(a)) for a in [i * math.pi / 2 / 8 for i in range(9)]]
    path = [(0.02 * i, 0.0) for i in range(15)] + arc + [(0.35, 0.05 + 0.02 * i) for i in range(1, 20)]
    v = lp.build(path, 'len', lambda x, y: True)['speed_limit']
    assert 0.08 < v < 0.16
