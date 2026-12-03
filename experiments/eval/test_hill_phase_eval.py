import math

import numpy as np
import pytest

from hill_phase_eval import forward_bins, height_at, lookahead, phase_at, physical_view

RAMP = dict(x0=0., y0=0., heading=math.pi / 2, up=.44, deck=.44, down=.44,
            height_m=.066, width=.66, s0=0.)


def test_hill_phases_include_transitions_on_rotated_ramp():
    assert [phase_at([RAMP], np.array([0., y, math.pi / 2]))[0]
            for y in (.20, .44, .60, .88, 1.11, 1.32)] == [
                'ascent', 'up_crest', 'deck', 'down_crest', 'descent', 'descent_exit']
    assert phase_at([RAMP], np.array([.20, .60, math.pi / 2])) is None
    assert phase_at([RAMP], np.array([0., .60, -math.pi / 2])) is None
    np.testing.assert_allclose(height_at([RAMP], [[0., .22], [0., .65], [0., 1.1]]),
                               [.033, .066, .033])


def test_visibility_rejects_ground_behind_a_crest():
    ramp = dict(RAMP, height_m=.11)
    pose = np.array([0., .10, math.pi / 2])
    ink = np.array([[0., 1.4], [0., .60]])
    actual = height_at([ramp], ink) + .001
    visible, *_ = physical_view([ramp], pose, ink, actual)
    assert len(visible) == 1
    np.testing.assert_array_equal(visible[0], ink[1])


def test_exact_cutoff_remains_in_its_band():
    np.testing.assert_array_equal(forward_bins(np.array([.309, .31, .36, .361, 1.30, 1.301, 2.201])),
                                  [-1, 0, 0, 1, 4, 5, 8])


def test_lookahead_counts_three_cell_gap_and_stops_at_longer_one():
    assert lookahead([True, False, False, False, True, True, False, False,
                      False, False, True]) == pytest.approx(.06)
