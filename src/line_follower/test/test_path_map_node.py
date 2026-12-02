"""The separate path_map_node: scipy-free path_map, fast thinning, safe bridging, 5-node pipeline."""
import math
import os

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from line_follower import path_map as PM  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.line_map import LineMap  # noqa: E402
from line_follower.planning.rule import RulePlanner  # noqa: E402
from line_follower.split import codec  # noqa: E402
from test_split_nodes import FakeNode, bev_frame, dist_to_track, poses, transport  # noqa: E402

W = 4      # line width in cells (2 cm)


def hline(img, y, x0, x1):
    img[y - W // 2:y + W // 2, x0:x1] = True


def blank():
    return np.zeros((200, 400), bool)


# ---- 1. scipy is gone ----------------------------------------------------------------
def test_no_scipy_import_in_path_map():
    path = os.path.join(os.path.dirname(__file__), '..', 'line_follower', 'path_map.py')
    with open(path) as f:
        src = f.read()
    for line in src.splitlines():
        stripped = line.strip()
        assert not stripped.startswith('import scipy'), stripped
        assert not stripped.startswith('from scipy'), stripped
        assert 'cKDTree' not in stripped


# ---- 2. fast bitwise thinning --------------------------------------------------------
def _reference_thin(b):
    """The previous cv2.filter2D implementation of _thin (same _LUT / _KERN)."""
    img = np.pad(b.astype(np.uint8), 1)
    while True:
        changed = False
        for step in (0, 1):
            code = cv2.filter2D(img, -1, PM._KERN, borderType=cv2.BORDER_CONSTANT)
            rm = PM._LUT[step][code] & (img > 0)
            if rm.any():
                img[rm] = 0
                changed = True
        if not changed:
            return img[1:-1, 1:-1] > 0


def _n_components(mask):
    n, _, _, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    return n - 1


def test_fast_bitwise_thin_preserves_connectivity_and_junctions():
    shapes = {}
    straight = blank()
    hline(straight, 100, 20, 380)
    shapes['straight'] = straight

    cross = blank()
    hline(cross, 100, 20, 380)
    cross[20:180, 198:202] = True
    shapes['cross'] = cross

    tee = blank()
    hline(tee, 100, 20, 380)
    tee[20:100, 198:202] = True
    shapes['tee'] = tee

    curve = blank()
    for x in range(20, 300):
        y = 160 - int(60 * math.sin((x - 20) / 280 * math.pi))
        curve[y - W // 2:y + W // 2, x] = True
    shapes['curve'] = curve

    for name, mask in shapes.items():
        out = PM.thin(mask)
        ref = _reference_thin(mask)
        assert np.array_equal(out, ref), name
        assert out.any() and not (out & ~mask).any(), name
        assert _n_components(out) == _n_components(mask), name
        assert _n_components(out) == 1, name
        # a thin line has no 2x2 solid block
        solid = out[:-1, :-1] & out[1:, :-1] & out[:-1, 1:] & out[1:, 1:]
        assert not solid.any(), name

    straight_out = PM.thin(straight)
    assert (straight_out.sum(axis=0) <= 1).all()


# ---- 3. safe bridging / confidence clean --------------------------------------------
def _gap_raw():
    raw = blank()
    hline(raw, 100, 20, 150)
    hline(raw, 100, 170, 300)                  # 20 cells = 10 cm gap
    return raw


def test_safe_bridge_blocks_close_empty_and_bridges_unseen_or_far_gap():
    raw = _gap_raw()
    seen = np.zeros(raw.shape, bool)
    near = np.zeros(raw.shape, np.uint8)
    near[...] = 245

    # (a) the gap was never seen -> bridge
    assert PM.build(raw, seen=seen, near_prio=near).bridges.sum() > 0

    # (a) the gap was only seen from far away -> bridge
    seen_far = np.zeros(raw.shape, bool)
    seen_far[80:120, 140:180] = True
    near_far = np.zeros(raw.shape, np.uint8)
    near_far[80:120, 140:180] = 165
    assert PM.build(raw, seen=seen_far, near_prio=near_far).bridges.sum() > 0

    # (b) the gap was seen empty from nearby -> no bridge over it
    seen_near = np.zeros(raw.shape, bool)
    seen_near[80:120, 140:180] = True
    near_close = np.zeros(raw.shape, np.uint8)
    near_close[80:120, 140:180] = 245
    assert PM.build(raw, seen=seen_near, near_prio=near_close).bridges.sum() == 0

    # (c) far, sub-2.5 cm isolated noise is dropped; the long / confident lines stay
    raw2 = blank()
    hline(raw2, 100, 20, 120)                       # main line, conf 220
    raw2[20:26, 349:351] = True                    # 6 cells ~ 3 cm piece, conf 150
    raw2[20, 200:202] = True                       # 2 cells ~ 1 cm speck, conf 150
    conf = np.zeros(raw2.shape, np.uint8)
    conf[98:102, 20:120] = 220
    conf[20:26, 349:351] = 150
    conf[20, 200:202] = 150
    r = PM.build(raw2, conf=conf)
    assert r.line[100, 60] and r.line[22, 350]
    assert not r.line[20, 200] and not r.line[20, 201]


# ---- 4. the full 5-node pipeline equals the single node ------------------------------
def _bev(pose, k):
    """Clean BEV of the test track with a 10 cm world-fixed, never-seen gap."""
    rows = np.arange(vision.BH)[:, None]
    cols = np.arange(vision.BW)[None, :]
    xs = vision.X_FAR - (rows + 0.5) * vision.RES
    ys = vision.Y_HALF - (cols + 0.5) * vision.RES
    px, py, th = pose
    X = px + xs * math.cos(th) - ys * math.sin(th)
    Y = py + xs * math.sin(th) + ys * math.cos(th)
    line = (dist_to_track(X, Y) < 0.012).astype(np.uint8) * 255
    valid = (np.abs(ys) < 0.25 + 0.6 * (xs - vision.X_NEAR)).astype(np.uint8) * 255
    gap = (X >= 0.60) & (X < 0.70) & (np.abs(Y) < 0.2)
    line[gap] = 0
    valid[gap] = 0
    return line, valid, None, None


def test_five_node_path_map_pipeline_equals_single_node():
    kw = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_hill_elev=True)
    direct = LineMap(map_path_map=True, map_planning_layer='path', **kw)
    authority_raw = LineMap(map_path_map=False, **kw)
    pm_node_map = LineMap(map_path_map=True, map_planning_layer='path', **kw)
    planning_mirror = LineMap(map_path_map=False, map_planning_layer='raw', **kw)
    single, split = FakeNode(direct), FakeNode(planning_mirror)
    p_single, p_split = RulePlanner(single), RulePlanner(split)

    rng = np.random.default_rng(7)
    queries = rng.uniform(-0.2, 2.0, (200, 2))
    slopes = ['flat'] * 10 + ['climb'] * 8 + ['deck'] * 6 + ['descent'] * 6 + ['flat'] * 30
    raw_extent = extent = None
    frames_with_bridge = 0
    for k, (x, y, yaw, travel) in enumerate(poses()):
        pose = (x, y, yaw)
        line, valid, add_only, far = _bev(pose, k)
        sl = slopes[k % len(slopes)]
        elev = 0.05 if sl in ('climb', 'deck') else 0.0
        freeze = travel > 0.05 and k % 3 == 0
        used = k % 11 != 6

        # follower_node: PerceptionStage writes its LineMap directly
        if freeze:
            direct.freeze(x, y, 0.15)
        if used:
            direct.update(line, valid, pose, add_only, far_mask=far, slope=sl, elev=elev)

        # perception_node -> map_node (raw authority)
        sink = codec.FrameSink()
        if freeze:
            sink.freeze(x, y, 0.15)
        if used:
            sink.update(line, valid, pose, add_only, far_mask=far, slope=sl, elev=elev)
        frame = transport(codec.make_frame(sink, pose, 0.0, 0.0, elev, travel, sl))
        rect = codec.apply_frame(authority_raw, frame)
        raw_extent = codec.union(raw_extent, rect)

        # map_node -> path_map_node (refine) -> planning mirror
        full = k % 20 == 19
        src_rect = raw_extent if full else rect
        upd = codec.paste_patch(pm_node_map, transport(codec.make_patch(authority_raw, src_rect, full=full)))
        extent = codec.union(extent, upd)
        target = extent if full else upd
        codec.paste_patch(planning_mirror,
                          transport(codec.make_refined_patch(pm_node_map, target, full=full)))

        frames_with_bridge += bool(pm_node_map.path is not None and (pm_node_map.path[pm_node_map.grid == 0] > 0).any())

        for node in (single, split):
            node.pose, node.travel = pose, travel
        p_single.replan()
        p_split.replan()
        assert split.path == single.path, k
        assert split.path_end == single.path_end, k
        assert split.t_point == single.t_point, k

        for X, Y in queries:
            assert planning_mirror.hit(X, Y) == direct.hit(X, Y), (k, X, Y, 'hit')
            assert planning_mirror.snap(X, Y) == direct.snap(X, Y), (k, X, Y, 'snap')
            assert planning_mirror.confidence(X, Y) == direct.confidence(X, Y), (k, X, Y, 'confidence')
        assert planning_mirror.trace(x, y, yaw) == direct.trace(x, y, yaw), k

    assert direct.path.any() and pm_node_map.path.any()
    assert frames_with_bridge > 0
