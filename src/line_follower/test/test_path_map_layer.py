"""path_map layer of LineMap (map_path_map / map_planning_layer) and the path_map builder."""
import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from line_follower import path_map as PM  # noqa: E402
from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.planning.rule import RulePlanner  # noqa: E402
from line_follower.split import codec  # noqa: E402
from test_split_nodes import FakeNode, bev_frame, poses, transport  # noqa: E402

W = 4      # line width in cells (2 cm)


def hline(img, y, x0, x1):
    img[y - W // 2:y + W // 2, x0:x1] = True


def vline(img, x, y0, y1):
    img[y0:y1, x - W // 2:x + W // 2] = True


def blank():
    return np.zeros((200, 400), bool)


# ---- builder (ported from experiments/eval/test_path_map.py) -------------------------
def test_aligned_10cm_gap_is_bridged():
    raw = blank()
    hline(raw, 100, 20, 150)
    hline(raw, 100, 170, 300)                   # 20 cells = 10 cm gap
    r = PM.build(raw)
    assert r.bridges.sum() > 0
    assert r.line[98:102, 150:170].any(axis=0).all()
    assert (r.state[r.bridges] == PM.BRIDGE).all()


def test_offset_parallel_line_not_bridged():
    raw = blank()
    hline(raw, 60, 20, 150)
    hline(raw, 100, 170, 300)
    assert PM.build(raw).bridges.sum() == 0


def test_20cm_gap_not_bridged():
    raw = blank()
    hline(raw, 100, 20, 130)
    hline(raw, 100, 170, 300)
    assert PM.build(raw).bridges.sum() == 0


def test_builder_keeps_every_raw_cell_but_single_specks():
    raw = blank()
    hline(raw, 100, 20, 300)
    vline(raw, 150, 20, 100)
    raw[30:32, 350:353] = True
    raw[20, 380] = True                         # single cell: dropped
    r = PM.build(raw)
    assert (r.line | ~raw)[raw & ~(np.arange(400)[None, :] == 380)].all()
    assert not r.line[20, 380]


# ---- LineMap layer -------------------------------------------------------------------
def put(m, y, x0, x1, width=W):
    """Draw a horizontal line at map row C0+y between map columns C0+x0..C0+x1 and refresh the path."""
    m.grid[C0 + y - width // 2:C0 + y + width // 2, C0 + x0:C0 + x1] = 255
    m.conf[C0 + y - width // 2:C0 + y + width // 2, C0 + x0:C0 + x1] = 200
    m.seen[C0 + y - 40:C0 + y + 40, C0 + x0 - 40:C0 + x1 + 40] = 255
    m.update_path((C0 + y - 40, C0 + x0 - 40, 80, x1 - x0 + 80))


def test_gap_12cm_bridged_and_state_3():
    m = LineMap(map_path_map=True)
    put(m, 0, 20, 150)
    put(m, 0, 170, 300)                         # 10 cm gap
    X = (160) * RES
    assert not (m.grid[C0 - 1:C0 + 1, C0 + 160] > 0).any()          # raw has the gap
    ys = [y * RES for y in (-2, -1, 0, 1)]
    br = [y for y in ys if m.path_state_at(X, y) == PM.BRIDGE]
    assert br and all(m.path_hit(X, y) for y in br)               # the bridge is one cell wide
    assert m.path_state_at(100 * RES, 0.0) == PM.LINE
    assert 0.0 < m.path_confidence(X, br[0]) < m.path_confidence(100 * RES, 0.0)
    assert m.path_state_at(100 * RES, 0.3) == PM.EMPTY or m.path_state_at(100 * RES, 0.3) == PM.UNKNOWN
    assert m.path_state_at(-3.0, 0.0) == PM.UNKNOWN


def test_offset_line_not_bridged_and_raw_never_lost():
    m = LineMap(map_path_map=True)
    put(m, -40, 20, 150)
    put(m, 0, 170, 300)                         # 20 cells = 10 cm offset sideways
    assert (m.path_state == PM.BRIDGE).sum() == 0
    raw = m.grid > 0
    assert (m.path[raw] > 0).all()


def test_bridge_removed_when_raw_fills_the_gap():
    m = LineMap(map_path_map=True)
    put(m, 0, 20, 150)
    put(m, 0, 170, 300)
    assert (m.path_state == PM.BRIDGE).any()
    put(m, 0, 150, 170)                         # the camera now sees the gap: raw line
    assert (m.path_state == PM.BRIDGE).sum() == 0 and m.path_state_at(160 * RES, 0.0) == PM.LINE


def test_planning_layer_path_makes_hit_see_the_gap():
    raw_m = LineMap(map_path_map=True)
    path_m = LineMap(map_path_map=True, map_planning_layer='path')
    for m in (raw_m, path_m):
        put(m, 0, 20, 150)
        put(m, 0, 170, 300)
    X = 160 * RES
    yb = next(y * RES for y in (-2, -1, 0, 1) if path_m.path_state_at(X, y * RES) == PM.BRIDGE)
    assert not raw_m.hit(X, yb) and path_m.hit(X, yb)
    assert path_m.confidence(X, yb) == path_m.path_confidence(X, yb) > 0
    pts, _ = path_m.trace(30 * RES, 0.0, 0.0, length=1.0)
    assert pts[-1][0] > 1.0                                  # follows straight across the gap
    assert path_m.snap(X, yb, 0.02) is not None and raw_m.snap(X, yb, 0.02) is None
    # explicit path_* work on a raw-planning map as well
    assert raw_m.path_hit(X, yb) and raw_m.path_snap(X, yb, 0.02) is not None
    assert raw_m.path_trace(30 * RES, 0.0, 0.0, length=1.0)[0][-1][0] > 1.0


def test_path_layer_needs_flag():
    with pytest.raises(ValueError):
        LineMap(map_planning_layer='path')
    with pytest.raises(ValueError):
        LineMap(map_planning_layer='nope')


def run_frames(maps, n=60):
    for k, (x, y, yaw, travel) in enumerate(poses(n)):
        pose = (x, y, yaw)
        line, valid, add_only, far = bev_frame(pose, k)
        for m in maps:
            if travel > 0.05 and k % 3 == 0:
                m.freeze(x, y, 0.15)
            if k % 11 != 6:
                m.update(line, valid, pose, add_only, far_mask=far)


def test_default_off_is_bit_identical():
    base, withpath = LineMap(), LineMap(map_path_map=True)
    assert base.path is None and base.path_state is None
    run_frames((base, withpath))
    for layer in ('grid', 'seen', 'conf', 'frozen'):
        assert np.array_equal(getattr(base, layer), getattr(withpath, layer)), layer
    # raw planning layer: every read function gives the same answer
    rng = np.random.default_rng(3)
    for X, Y in rng.uniform(-0.2, 1.8, (300, 2)):
        assert base.hit(X, Y) == withpath.hit(X, Y)
        assert base.confidence(X, Y) == withpath.confidence(X, Y)
        assert base.snap(X, Y) == withpath.snap(X, Y)
    assert base.trace(0.0, 0.0, 0.0) == withpath.trace(0.0, 0.0, 0.0)
    # raw line is never lost, except single-cell specks (noise)
    g = (withpath.grid > 0).astype(np.uint8)
    n8 = cv2.filter2D(g, -1, np.ones((3, 3), np.float32), borderType=cv2.BORDER_CONSTANT) - g
    assert (withpath.path[(g > 0) & (n8 > 0)] > 0).all() and withpath.path.any()


def test_path_layer_is_function_of_grid():
    """Incremental rebuilds equal one rebuild of the final grid."""
    inc, once = LineMap(map_path_map=True), LineMap(map_path_map=True)
    run_frames((inc,))
    once.grid[...] = inc.grid
    once.seen[...] = inc.seen
    once.update_path((0, 0, 2400, 2400))
    assert np.array_equal(inc.path, once.path)
    assert np.array_equal(inc.path_state, once.path_state)


@pytest.mark.parametrize('layer', ['raw', 'path'])
def test_split_mirror_path_equals_single_node(layer):
    kw = dict(map_path_map=True, map_planning_layer=layer)
    direct, authority, mirror = LineMap(**kw), LineMap(**kw), LineMap(**kw)
    single, split = FakeNode(direct), FakeNode(mirror)
    p_single, p_split = RulePlanner(single), RulePlanner(split)
    extent = None
    for k, (x, y, yaw, travel) in enumerate(poses()):
        pose = (x, y, yaw)
        line, valid, add_only, far = bev_frame(pose, k)
        freeze, used = travel > 0.05 and k % 3 == 0, k % 11 != 6
        if freeze:
            direct.freeze(x, y, 0.15)
        if used:
            direct.update(line, valid, pose, add_only, far_mask=far)
        sink = codec.FrameSink()
        if freeze:
            sink.freeze(x, y, 0.15)
        if used:
            sink.update(line, valid, pose, add_only, far_mask=far)
        frame = transport(codec.make_frame(sink, pose, 0.01, 0.0, 0.0, travel, 'flat'))
        rect = codec.apply_frame(authority, frame)
        extent = codec.union(extent, rect)
        codec.paste_patch(mirror, transport(codec.make_patch(authority, rect)))
        if k % 20 == 19:
            codec.paste_patch(mirror, transport(codec.make_patch(authority, extent, full=True)))
        for name in ('grid', 'seen', 'conf', 'path', 'path_state'):
            assert np.array_equal(getattr(mirror, name), getattr(direct, name)), (k, name)
        for node in (single, split):
            node.pose, node.travel = pose, travel
        p_single.replan()
        p_split.replan()
        assert split.path == single.path and split.path_end == single.path_end, k
    assert direct.path.any()
