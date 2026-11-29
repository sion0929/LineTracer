"""Near-priority map: a line seen only from far enters after map_far_confirm sightings in a row."""
import numpy as np

from line_follower import vision
from line_follower.line_map import RES, LineMap


def observation(distance, hit, width=3):
    valid = np.zeros((vision.BH, vision.BW), np.uint8)
    row = round((vision.X_FAR - distance) / RES)
    col = round(vision.Y_HALF / RES)
    valid[row - 1:row + 2, col - width:col + width] = 255
    return (valid.copy() if hit else np.zeros_like(valid)), valid


def far_map(confirm):
    return LineMap(map_near_priority=True, map_near_margin=0, map_far_confirm=confirm)


def test_far_line_needs_consecutive_sightings():
    distance = 1.2
    line, valid = observation(distance, hit=True)
    mapping = far_map(3)
    for _ in range(2):
        mapping.update(line, valid, (0.0, 0.0, 0.0))
    assert not mapping.hit(distance, 0.0)
    mapping.update(line, valid, (0.0, 0.0, 0.0))
    assert mapping.hit(distance, 0.0)


def test_far_flicker_never_enters():
    distance = 1.2
    line, valid = observation(distance, hit=True)
    empty, _ = observation(distance, hit=False)
    mapping = far_map(3)
    for frame in range(8):
        mapping.update(line if frame % 2 == 0 else empty, valid, (0.0, 0.0, 0.0))
    assert not mapping.hit(distance, 0.0)


def test_near_line_enters_at_once_and_default_is_unchanged():
    near = 0.4
    line, valid = observation(near, hit=True)
    mapping = far_map(3)
    mapping.update(line, valid, (0.0, 0.0, 0.0))
    assert mapping.hit(near, 0.0)
    far_line, far_valid = observation(1.2, hit=True)
    plain = far_map(0)
    plain.update(far_line, far_valid, (0.0, 0.0, 0.0))
    assert plain.hit(1.2, 0.0)


def test_cut_thick_keeps_a_line_crossed_by_a_shadow_band():
    mask = np.zeros((vision.BH, vision.BW), np.uint8)
    col = vision.BW // 2
    mask[:, col - 2:col + 2] = 255                       # 2 cm line along x
    mask[80:100, :] = 255                                # 10 cm shadow band across it
    out = vision.cut_thick(mask, 0.035)
    assert out[80:100, :].max() == 0                     # band removed
    assert (out[:70, col - 2:col + 2] > 0).mean() > 0.9  # line kept on both sides
    assert (out[110:, col - 2:col + 2] > 0).mean() > 0.9
    assert vision.cut_thick(mask, 0.0) is mask


def test_far_miss_keep_far_misses_do_not_erase_but_near_misses_do():
    """map_far_miss_keep: the far band finds few lines across it, so its misses keep the line."""
    distance = 1.2
    line, valid = observation(distance, hit=True)
    empty, _ = observation(distance, hit=False)
    for keep, kept in ((0, False), (169, True)):
        mapping = LineMap(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_far_miss_keep=keep)
        for _ in range(3):
            mapping.update(line, valid, (0.0, 0.0, 0.0))
        assert mapping.hit(distance, 0.0)
        for _ in range(5):
            mapping.update(empty, valid, (0.0, 0.0, 0.0))
        assert bool(mapping.hit(distance, 0.0)) == kept
        if kept:                                        # driven closer: a near miss erases it
            near_empty, near_valid = observation(0.4, hit=False)
            mapping.update(near_empty, near_valid, (distance - 0.4, 0.0, 0.0))
            assert not mapping.hit(distance, 0.0)
