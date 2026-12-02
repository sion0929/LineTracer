"""map_hill_elev: IMU slope/elev drives hill-line protection and ramp-side cleanup.

The map writes from the same BEV masks the stage hands it; these tests call LineMap.update
directly (no ROS), with the slope / elev the perception stage passes.
"""
import math

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from line_follower import vision  # noqa: E402
from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.split import codec  # noqa: E402


def _seg_dist(X, Y, ax, ay, bx, by):
    ux, uy = bx - ax, by - ay
    L2 = ux * ux + uy * uy
    t = np.clip(((X - ax) * ux + (Y - ay) * uy) / L2, 0.0, 1.0)
    return np.hypot(X - ax - t * ux, Y - ay - t * uy)


def bev_masks(segments=(), valid_half=None):
    """BEV line / valid masks; segments are (x0, y0, x1, y1, half_width) in the robot frame."""
    rows, cols = np.arange(vision.BH), np.arange(vision.BW)
    xs = vision.X_FAR - (rows[:, None] + 0.5) * vision.RES + 0.0 * cols[None, :]
    ys = vision.Y_HALF - (cols[None, :] + 0.5) * vision.RES + 0.0 * rows[:, None]
    line = np.zeros(xs.shape, np.uint8)
    for x0, y0, x1, y1, w in segments:
        line[_seg_dist(xs, ys, x0, y0, x1, y1) < w] = 255
    if valid_half is None:
        valid = np.full(xs.shape, 255, np.uint8)
    else:
        valid = (np.abs(ys) <= valid_half).astype(np.uint8) * 255
    line &= valid
    return line, valid


def cell(arr, x, y, r=2):
    """Max of arr in a small window around the map cell (odom x, y)."""
    i = int(round(y / RES)) + C0
    j = int(round(x / RES)) + C0
    return int(arr[i - r:i + r + 1, j - r:j + r + 1].max())


def test_map_hill_elev_off_is_bit_identical():
    off = LineMap(map_near_priority=True, map_far_confirm=3)
    explicit = LineMap(map_near_priority=True, map_far_confirm=3, map_hill_elev=False)
    pose = (0.0, 0.0, 0.0)
    frames = [
        (bev_masks([(0.40, 0.0, 0.90, 0.0, 0.012)]), 'flat', 0.0),
        (bev_masks([(0.45, 0.25, 0.75, 0.25, 0.012)]), 'flat', 0.0),
        (bev_masks([]), 'flat', 0.0),
        (bev_masks([(0.35, -0.10, 0.90, -0.10, 0.012)]), 'flat', 0.0),
    ]
    for (line, valid), slope, elev in frames:
        off.update(line, valid, pose, slope=slope, elev=elev)
        explicit.update(line, valid, pose, slope=slope, elev=elev)
    for layer in ('grid', 'seen', 'conf', 'near'):
        assert np.array_equal(getattr(off, layer), getattr(explicit, layer)), layer


def test_hill_elev_preserves_deck_line_against_flat_misses():
    m = LineMap(map_near_priority=True, map_far_confirm=3, map_hill_elev=True)
    pose = (0.0, 0.0, 0.0)
    # flat frame first: the near ground ahead is a seen empty floor
    line, valid = bev_masks([])
    m.update(line, valid, pose, slope='flat', elev=0.0)
    # on the deck: a line on the near/mid surface (confidence >= 200) is written
    line, valid = bev_masks([(0.35, 0.0, 0.80, 0.0, 0.012)])
    m.update(line, valid, pose, slope='deck', elev=0.06)
    assert cell(m.grid, 0.50, 0.0) > 0
    assert cell(m.hill_line, 0.50, 0.0) > 0
    # back on flat ground the same empty near floor must not erase the confirmed hill line
    line, valid = bev_masks([])
    m.update(line, valid, pose, slope='flat', elev=0.0)
    assert cell(m.grid, 0.50, 0.0) > 0


def test_hill_elev_clears_ramp_side_false_lines_and_close_empty():
    m = LineMap(map_near_priority=True, map_far_confirm=3, map_hill_elev=True)
    pose = (0.0, 0.0, 0.0)
    # flat ground writes a false side line (across 0.32 m, conf < 235), a near false line on
    # the ramp surface, and a high-confidence real line (conf >= 245) on the other side
    line, valid = bev_masks([
        (0.60, 0.32, 0.85, 0.32, 0.012),      # ramp side false line: across 0.32
        (0.40, 0.18, 0.55, 0.18, 0.012),      # near surface false line
        (0.35, -0.32, 0.50, -0.32, 0.012),    # high-confidence real line
    ])
    m.update(line, valid, pose, slope='flat', elev=0.0)
    assert cell(m.grid, 0.70, 0.32) > 0
    assert cell(m.grid, 0.45, 0.18) > 0
    assert cell(m.grid, 0.45, -0.32) > 0

    # climb: anchor the hill (narrow valid view; the near empty surface clears the near false line)
    line, valid = bev_masks([], valid_half=0.25)
    m.update(line, valid, pose, slope='climb', elev=0.06)
    # deck: the centre line is written; the ramp-side false line is cleaned up retroactively
    line, valid = bev_masks([(0.35, 0.0, 0.85, 0.0, 0.012)], valid_half=0.25)
    m.update(line, valid, pose, slope='deck', elev=0.06)

    assert cell(m.grid, 0.70, 0.32) == 0                 # ramp-side false line removed
    assert cell(m.grid, 0.45, 0.18) == 0                 # near empty floor removed the flat false line
    assert cell(m.hill_line, 0.50, 0.0) > 0              # centre hill line kept
    assert cell(m.grid, 0.50, 0.0) > 0
    assert cell(m.grid, 0.45, -0.32) > 0                 # high-confidence real line kept


def test_hill_elev_split_codec_matches_single_node():
    direct = LineMap(map_near_priority=True, map_far_confirm=3, map_hill_elev=True)
    split = LineMap(map_near_priority=True, map_far_confirm=3, map_hill_elev=True)
    seq = [('flat', 0.00, 0.000), ('climb', 0.03, 0.050), ('climb', 0.04, 0.085),
           ('deck', 0.06, 0.105), ('deck', 0.06, 0.125), ('descent', 0.03, 0.060),
           ('flat', 0.00, 0.000)]
    for k, (slope, elev, x) in enumerate(seq):
        pose = (x, 0.0, 0.0)
        segs = [(0.35, 0.0, 0.85, 0.0, 0.012)]
        if k % 2 == 0:
            segs.append((0.60, 0.32, 0.85, 0.32, 0.012))
        line, valid = bev_masks(segs)
        elev32 = codec.f32(elev)
        direct.update(line, valid, pose, slope=slope, elev=elev32)

        sink = codec.FrameSink()
        sink.update(line, valid, pose, slope=slope, elev=elev32)
        frame = codec.make_frame(sink, pose, elev=elev32, slope=slope)
        assert codec.grid_matches(frame)
        codec.apply_frame(split, frame)

        for layer in ('grid', 'seen', 'conf'):
            assert np.array_equal(getattr(direct, layer), getattr(split, layer)), (k, layer)


def test_tipped_uses_tighter_deck_threshold_only_on_deck():
    from line_follower.perception.stage import tipped

    rest = math.radians(0.33)
    body_15 = rest - math.radians(1.5)
    body_05 = rest - math.radians(0.5)
    assert tipped(body_15, rest, 0.0, 3.0, deck_deg=1.0, on_deck=True)
    assert not tipped(body_05, rest, 0.0, 3.0, deck_deg=1.0, on_deck=True)
    assert not tipped(body_15, rest, 0.0, 3.0, deck_deg=1.0, on_deck=False)


def test_deck_far_confirm_two_and_closer_trim():
    m = LineMap(map_near_priority=True, map_far_confirm=3, map_hill_elev=True)
    pose = (0.0, 0.0, 0.0)
    # Far segment beyond ~0.95 m has cobs < 180: enters after 2 consecutive sightings on deck.
    far_line, valid = bev_masks([(1.05, 0.0, 1.25, 0.0, 0.015)])
    m.update(far_line, valid, pose, slope='deck', elev=0.06)
    assert cell(m.grid, 1.15, 0.0) == 0
    m.update(far_line, valid, pose, slope='deck', elev=0.06)
    assert cell(m.grid, 1.15, 0.0) > 0

    # A single empty observation on deck (e.g., sub-1 deg crest-onset frame) keeps the cell,
    # while a 2nd consecutive closer empty observation cleanly trims a non-hill_line cell (no slab smear).
    empty, valid = bev_masks([])
    m.update(empty, valid, (0.50, 0.0, 0.0), slope='deck', elev=0.06)
    assert cell(m.grid, 1.15, 0.0) > 0
    m.update(empty, valid, (0.50, 0.0, 0.0), slope='deck', elev=0.06)
    assert cell(m.grid, 1.15, 0.0) == 0

    # Whereas an on-surface deck observation (cobs >= 195) is recorded as hill_line and kept across flat misses.
    near_line, valid = bev_masks([(0.40, 0.0, 0.75, 0.0, 0.012)])
    m.update(near_line, valid, (0.0, 0.0, 0.0), slope='deck', elev=0.06)
    assert cell(m.hill_line, 0.55, 0.0) > 0
    m.update(empty, valid, (0.0, 0.0, 0.0), slope='flat', elev=0.0)
    assert cell(m.grid, 0.55, 0.0) > 0
