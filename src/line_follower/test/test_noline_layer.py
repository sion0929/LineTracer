"""Optional no-line confidence layer (map_noline): parity, feature updates, LUT and three states.

The parity test loads line_map.py from commit 07427890 with ``git show`` (read only), so it
compares against the code exactly as it was before this option existed.  The table is the
``lut_dline`` fit of experiments/noline_layer/NOLINE_REPORT.md; see perception/noline_lut.py.
"""
import importlib
import importlib.util
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from line_follower import vision
from line_follower.line_map import C0, RES, LineMap
from line_follower.perception import noline_lut as nl
from test_hill_elev_map import bev_masks, cell
from test_linemap_far_confirm import observation

ROOT = Path(__file__).resolve().parents[3]
MAP_PATH = 'src/line_follower/line_follower/line_map.py'
REF = '07427890'


def _ref_source(relative):
    try:
        proc = subprocess.run(['git', 'show', f'{REF}:{relative}'], cwd=ROOT,
                              capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        pytest.skip('git is not available')
    if proc.returncode != 0:
        pytest.skip(f'git show {REF}:{relative} failed')
    return proc.stdout


def _load_ref(tmp_path):
    path = tmp_path / 'line_map_ref.py'
    path.write_text(_ref_source(MAP_PATH))
    importlib.import_module('line_follower')
    spec = importlib.util.spec_from_file_location(
        'line_follower._line_map_ref_07427890', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _cell(distance):
    return C0, C0 + round(distance / RES)


def _same(a, b):
    if a is None or b is None:
        return a is b
    return np.array_equal(a, b)


LAYERS = ('grid', 'seen', 'conf', 'frozen', 'restored', 'near', 'miss', 'pend', 'hill_line',
          'hits', 'src', 'age', 'p_line', 'path', 'path_state', 'logodds', 'obstacle')


def test_off_is_bit_identical_to_07427890(tmp_path):
    ref = _load_ref(tmp_path)
    options = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3,
                   map_hill_elev=True, map_obs_layers=True, map_miss_confirm=2,
                   map_deck_far_confirm=1)
    pairs = [
        (ref.LineMap(**options), LineMap(**options)),
        (ref.LineMap(**options, map_p_line=True), LineMap(**options, map_p_line=True)),
    ]
    for old, new in pairs:
        assert getattr(new, 'n_empty', None) is None
    for k in range(48):
        distance = 0.4 + 0.75 * (k % 8) / 7.0
        line, valid = observation(distance, hit=(k % 5 != 3))
        add_only = valid if k % 4 == 0 else None
        far = valid.copy() if k % 3 == 0 else None
        if far is not None:
            far[:vision.BH // 3] = 0
        slope = ('flat', 'flat', 'climb', 'deck', 'descent')[k % 5]
        pose = (0.0, 0.0, 0.0)
        rects = [m.update(line, valid, pose, add_only=add_only, far_mask=far, slope=slope)
                 for old, new in pairs for m in (old, new)]
        assert rects[0] == rects[1] and rects[2] == rects[3], k
        for old, new in pairs:
            for name in LAYERS:
                assert _same(getattr(old, name), getattr(new, name)), (k, name)
    for old, new in pairs:
        for name in LAYERS:
            assert _same(getattr(old, name), getattr(new, name)), name


def test_map_noline_does_not_change_existing_layers():
    options = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3,
                   map_hill_elev=True, map_obs_layers=True)
    off = LineMap(**options)
    on = LineMap(**options, map_noline=True)
    for k in range(36):
        distance = 0.4 + 0.7 * (k % 7) / 6.0
        line, valid = observation(distance, hit=(k % 4 != 2))
        pose = (0.4 * (k % 3), 0.0, 0.0)
        slope = ('flat', 'climb', 'deck')[k % 3]
        rect_off = off.update(line, valid, pose, slope=slope)
        rect_on = on.update(line, valid, pose, slope=slope)
        assert rect_off == rect_on, k
        for name in ('grid', 'seen', 'conf', 'near', 'miss', 'hill_line', 'hits'):
            assert _same(getattr(off, name), getattr(on, name)), (k, name)
    assert on.n_empty is not None and math.isnan(off.empty_probability(0.0, 0.0))


def test_n_empty_band_and_hill_updates():
    # a near empty observation on a flat frame
    m = LineMap(map_noline=True)
    line, valid = observation(0.4, hit=False)
    m.update(line, valid, (0.0, 0.0, 0.0), slope='flat')
    i, j = _cell(0.4)
    assert m.n_empty[i, j] == 1
    assert m.nl_band[i, j] == nl.NEAR
    assert m.nl_hill[i, j] == 0                 # saw flat empty -> not hill-only
    assert m.nl_line[i, j] == 0

    # the same cell observed empty from the mid band keeps the nearer band
    line, valid = observation(0.8, hit=False)
    m.update(line, valid, (-0.4, 0.0, 0.0), slope='flat')   # cell at odom x = 0.4
    assert m.n_empty[i, j] == 2
    assert m.nl_band[i, j] == nl.NEAR

    # a fresh map: mid only, then far only
    mid = LineMap(map_noline=True)
    line, valid = observation(0.8, hit=False)
    mid.update(line, valid, (0.0, 0.0, 0.0), slope='flat')
    im, jm = _cell(0.8)
    assert mid.nl_band[im, jm] == nl.MID
    far = LineMap(map_noline=True)
    line, valid = observation(1.2, hit=False)
    far.update(line, valid, (0.0, 0.0, 0.0), slope='flat')
    iff, jf = _cell(1.2)
    assert far.nl_band[iff, jf] == nl.FAR

    # hill-only: an empty observation only on a climb frame keeps the flag 1
    hill = LineMap(map_noline=True)
    line, valid = observation(0.4, hit=False)
    hill.update(line, valid, (0.0, 0.0, 0.0), slope='climb', elev=0.06)
    assert hill.n_empty[i, j] == 1
    assert hill.nl_hill[i, j] == 1               # no flat empty observation yet
    hill.update(line, valid, (0.0, 0.0, 0.0), slope='flat')
    assert hill.nl_hill[i, j] == 0

    # line observations set the ever-line flag and do not count as empty
    ever = LineMap(map_noline=True)
    line, valid = observation(0.4, hit=True)
    ever.update(line, valid, (0.0, 0.0, 0.0), slope='flat')
    assert ever.nl_line[i, j] == 1
    assert ever.n_empty[i, j] == 0
    # the flag persists through erasure (unlike the p_line hit counter)
    ever.update(np.zeros_like(line), valid, (0.0, 0.0, 0.0), slope='flat')
    assert ever.grid[i, j] == 0
    assert ever.nl_line[i, j] == 1

    # n_empty saturates at 255
    sat = LineMap(map_noline=True)
    sat.n_empty[i, j] = 254
    empty_line, empty_valid = observation(0.4, hit=False)
    sat.update(empty_line, empty_valid, (0.0, 0.0, 0.0), slope='flat')
    assert sat.n_empty[i, j] == 255
    sat.update(empty_line, empty_valid, (0.0, 0.0, 0.0), slope='flat')
    assert sat.n_empty[i, j] == 255


def test_lut_bins_and_hand_checked_cells():
    assert nl.TABLE.shape == (5, 7, 4, 2, 2)
    assert [nl.ne_bin(n) for n in (0, 1, 2, 3, 4, 5, 8, 9, 16, 17, 255)] == \
        [0, 1, 2, 3, 3, 4, 4, 5, 5, 6, 6]
    assert [nl.d_line_bin(d) for d in (0.0, 0.01, 0.011, 0.02, 0.021, 0.05, 0.051, 0.10, 0.101)] == \
        [0, 0, 1, 1, 2, 2, 3, 3, 4]
    # exact 1/2/5/10 cm on the 5 mm grid often comes out a few ULP above the literal; the offline
    # fit puts it in the lower bin (edges +0.1 mm, side='right'), so the accessor must too.
    assert [nl.d_line_bin(np.nextafter(v, 1.0)) for v in (0.01, 0.02, 0.05, 0.10)] == [0, 1, 2, 3]
    assert nl.TABLE[0, 0, 3, 1, 0] == pytest.approx(0.208337)
    assert nl.TABLE[4, 6, 0, 0, 0] == pytest.approx(0.999984)
    assert nl.TABLE[4, 6, 0, 0, 1] == pytest.approx(0.998576)
    assert nl.empty_probability(4, 6, 0, 0, 1) == pytest.approx(0.998576)

    # accessor picks the same cell from the stored layer features
    m = LineMap(map_noline=True)
    i, j = C0, C0
    m.seen[i, j] = 255
    m.n_empty[i, j] = 17
    m.nl_band[i, j] = nl.NEAR
    m.nl_hill[i, j] = 1                         # hill-only
    m.nl_line[i, j] = 1
    x, y = 0.0, 0.0
    assert m._noline_line_distance(x, y) > 0.1001   # capped just past the last bin edge
    assert m.empty_probability(x, y) == pytest.approx(nl.TABLE[4, 6, 0, 0, 1])


def test_line_state_three_states():
    m = LineMap(map_noline=True, map_p_line=True)
    i, j = C0, C0
    m.seen[i, j] = 255
    m.grid[i, j] = 255
    m.p_line[i, j] = 255
    assert m.line_state(0.0, 0.0) == 1

    # a weaker calibrated line probability is uncertain
    m.p_line[i, j] = int(0.90 * 255)
    assert m.line_state(0.0, 0.0) == 0

    # without p_line a line is never "sure", only uncertain
    no_p = LineMap(map_noline=True)
    no_p.seen[i, j] = 255
    no_p.grid[i, j] = 255
    assert no_p.line_state(0.0, 0.0) == 0

    # sure empty: far from any grid line, LUT >= 0.998
    e = LineMap(map_noline=True)
    e.seen[i, j] = 255
    e.n_empty[i, j] = 17
    e.nl_band[i, j] = nl.NEAR
    e.nl_hill[i, j] = 0
    e.nl_line[i, j] = 0
    assert e.empty_probability(0.0, 0.0) >= 0.998
    assert e.line_state(0.0, 0.0) == -1

    # uncertain: a weak / low-probability LUT cell
    u = LineMap(map_noline=True)
    u.seen[i, j] = 255
    u.n_empty[i, j] = 1
    u.nl_band[i, j] = nl.FAR
    u.nl_hill[i, j] = 0
    u.nl_line[i, j] = 0
    assert u.line_state(0.0, 0.0) == 0

    # unseen and no-layer maps are NaN
    assert math.isnan(u.line_state(50.0, 50.0))
    off = LineMap()
    assert math.isnan(off.empty_probability(0.0, 0.0))
    assert math.isnan(off.line_state(0.0, 0.0))


def test_weak_keep_flags_weak_erasure_but_grid_is_unchanged():
    options = dict(map_noline=True)
    off = LineMap(**options)
    weak = LineMap(**options, map_noline_weak_keep=True)
    line, valid = observation(0.4, hit=True)
    for m in (off, weak):
        m.update(line, valid, (0.0, 0.0, 0.0), slope='flat')
    i, j = _cell(0.4)
    assert off.grid[i, j] > 0 and weak.grid[i, j] > 0

    # erase it with a far-band empty observation (robot is 0.8 m behind the cell)
    empty, far_valid = observation(1.2, hit=False)
    for m in (off, weak):
        m.update(empty, far_valid, (-0.8, 0.0, 0.0), slope='flat')
    assert np.array_equal(off.grid, weak.grid)          # grid behaves exactly as before
    assert weak.grid[i, j] == 0
    assert off.weak_erased is None
    assert weak.weak_erased[i, j] == 1
    assert weak.line_state(0.4, 0.0) == 0               # uncertain, never sure empty

    # a near empty observation clears the flag
    near_empty, near_valid = observation(0.4, hit=False)
    weak.update(near_empty, near_valid, (0.0, 0.0, 0.0), slope='flat')
    assert weak.weak_erased[i, j] == 0

    # deck / hill frames are weak too, even in the mid band
    deck = LineMap(map_noline=True, map_noline_weak_keep=True)
    line, valid = observation(0.8, hit=True)
    deck.update(line, valid, (0.0, 0.0, 0.0), slope='flat')
    id, jd = _cell(0.8)
    assert deck.grid[id, jd] > 0
    empty, valid = observation(0.8, hit=False)
    deck.update(empty, valid, (0.0, 0.0, 0.0), slope='deck', elev=0.06)
    assert deck.grid[id, jd] == 0
    assert deck.weak_erased[id, jd] == 1
    assert deck.line_state(0.8, 0.0) == 0
