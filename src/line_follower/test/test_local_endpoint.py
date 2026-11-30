"""LineMap.local_endpoint: the map path ahead and why it ends."""
import types

import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.perception.stage import PerceptionStage  # noqa: E402


def cell(v):
    return int(round(v / RES)) + C0


def hline(m, x0, x1, y=0.0, w=2):
    i = cell(y)
    m.grid[i - w:i + w, cell(x0):cell(x1)] = 255
    m.seen[i - 15:i + 15, cell(x0):cell(x1)] = 255


def test_unseen_end_and_length():
    m = LineMap()
    hline(m, 0.0, 1.0)
    r = m.local_endpoint(0.1, 0.0, 0.0)
    assert r['kind'] == 'unseen'
    assert r['end'][0] == pytest.approx(1.0, abs=0.06)
    assert r['length'] == pytest.approx(0.9, abs=0.07)
    assert r['points'][0][0] == pytest.approx(0.1, abs=0.02)


def test_ends_where_seen_empty():
    m = LineMap()
    hline(m, 0.0, 1.0)
    m.seen[cell(-0.2):cell(0.2), cell(1.0):cell(1.3)] = 255      # looked beyond the end, saw nothing
    r = m.local_endpoint(0.1, 0.0, 0.0)
    assert r['kind'] == 'ends'


def test_t_bar_is_finish():
    m = LineMap()
    hline(m, 0.0, 1.0)
    m.grid[cell(-0.3):cell(0.3), cell(1.0) - 2:cell(1.0) + 2] = 255   # bar across the end
    r = m.local_endpoint(0.1, 0.0, 0.0)
    assert r['kind'] == 'finish'


def test_long_line_len():
    m = LineMap()
    hline(m, 0.0, 6.0)
    r = m.local_endpoint(0.1, 0.0, 0.0, length=2.0)
    assert r['kind'] == 'len'
    assert r['length'] == pytest.approx(2.0, abs=0.05)


def test_pose_off_the_map_falls_back_to_pose():
    r = LineMap().local_endpoint(0.0, 0.0, 0.0)
    assert r['kind'] == 'unseen' and r['points'] == [(0.0, 0.0)] and r['length'] == 0.0


def test_default_off_leaves_node_unset():
    node = types.SimpleNamespace(pose=(0.1, 0.0, 0.0), map=LineMap(),
                                 get_parameter=lambda k: types.SimpleNamespace(value=0))
    st = PerceptionStage.__new__(PerceptionStage)
    st.node, st.n_local = node, 0
    for _ in range(10):
        st.update_local_endpoint()
    assert not hasattr(node, 'local_path') and not hasattr(node, 'local_kind')


def test_every_n_sets_node_attributes():
    m = LineMap()
    hline(m, 0.0, 1.0)
    node = types.SimpleNamespace(pose=(0.1, 0.0, 0.0), map=m,
                                 get_parameter=lambda k: types.SimpleNamespace(value=5))
    st = PerceptionStage.__new__(PerceptionStage)
    st.node, st.n_local = node, 0
    for _ in range(4):
        st.update_local_endpoint()
    assert not hasattr(node, 'local_kind')
    st.update_local_endpoint()
    assert node.local_kind == 'unseen' and node.local_end[0] == pytest.approx(1.0, abs=0.06)
