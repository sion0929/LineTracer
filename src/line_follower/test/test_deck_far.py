import numpy as np

from line_follower import vision
from line_follower.line_map import C0, RES, LineMap


def test_deck_far_hit_enters_immediately_and_only_nearer_misses_can_erase():
    kwargs = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3,
                  map_hill_elev=True, map_deck_far_confirm=1)
    lm = LineMap(**kwargs)
    line = np.zeros((vision.BH, vision.BW), np.uint8)
    valid = np.full_like(line, 255)
    row = round((vision.X_FAR - 1.15) / RES)
    col = round(vision.Y_HALF / RES)
    line[row - 2:row + 3, col - 2:col + 3] = 255
    cell = (C0, C0 + round(1.15 / RES))
    pose = (0., 0., 0.)

    lm.update(line, valid, pose, slope='flat')
    assert lm.grid[cell] == 0
    lm.update(np.zeros_like(line), valid, pose, slope='flat')  # reset pending confirmation
    lm.update(line, valid, pose, slope='deck')
    assert lm.grid[cell] == 255
    for _ in range(3):
        lm.update(np.zeros_like(line), valid, pose, slope='deck')
    assert lm.grid[cell] == 255
    lm.update(np.zeros_like(line), valid, (0.5, 0., 0.), slope='descent')
    assert lm.grid[cell] == 0


def test_deck_crossline_fills_only_short_valid_far_row_gaps():
    from line_follower.perception.stage import deck_far_crossline

    line = np.zeros((vision.BH, vision.BW), np.uint8)
    valid = np.full_like(line, 255)
    row = round((vision.X_FAR - 1.10) / RES)
    near = round((vision.X_FAR - 0.65) / RES)
    line[row, [1, 5, 11, 15, 20, 25]] = 255
    line[near, [1, 5]] = 255
    valid[row, 13] = 0

    assert deck_far_crossline(line, valid, 'flat', True) is line
    assert deck_far_crossline(line, valid, 'deck', False) is line
    expected = line.copy()
    expected[row, 2:5] = 255
    np.testing.assert_array_equal(deck_far_crossline(line, valid, 'deck', True), expected)
