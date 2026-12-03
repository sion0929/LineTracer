"""Optional calibrated p_line layer: LUT updates, accessor, and off/on parity.

The parity test loads the original line_map.py / codec.py from HEAD with ``git show`` (read only),
so it can compare against the code as it was before this option existed.
"""
import importlib
import importlib.util
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from line_follower import vision
from line_follower.line_map import C0, RES, LineMap
from line_follower.perception import p_line_lut as lut
from line_follower.split import codec
from test_linemap_far_confirm import observation

ROOT = Path(__file__).resolve().parents[3]
MAP_PATH = 'src/line_follower/line_follower/line_map.py'
CODEC_PATH = 'src/line_follower/line_follower/split/codec.py'


def _head_source(relative):
    try:
        proc = subprocess.run(['git', 'show', f'HEAD:{relative}'], cwd=ROOT,
                              capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        pytest.skip('git is not available')
    if proc.returncode != 0:
        pytest.skip(f'git show HEAD:{relative} failed')
    return proc.stdout


def _load_head(tmp_path, name, relative):
    path = tmp_path / (name.rsplit('.', 1)[-1] + '.py')
    path.write_text(_head_source(relative))
    importlib.import_module(name.rpartition('.')[0])
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _cell(distance):
    return C0, C0 + round(distance / RES)


def _write(mapping, distance, hit=True, slope='flat'):
    line, valid = observation(distance, hit=hit)
    mapping.update(line, valid, (0.0, 0.0, 0.0), slope=slope)
    return _cell(distance)


def _band(distance):
    return lut.NEAR if distance < 0.6 else (lut.MID if distance <= 1.0 else lut.FAR)


def test_p_line_follows_lut_for_synthetic_writes():
    # 1 hit, near, flat
    mapping = LineMap(map_p_line=True)
    i, j = _write(mapping, 0.4)
    assert mapping.hits[i, j] == 1
    assert mapping.p_line[i, j] == lut.probability_u8(1, lut.NEAR, False)
    assert mapping.line_probability(0.4, 0.0) == pytest.approx(
        lut.probability_u8(1, lut.NEAR, False) / 255.0)

    # one far write
    mapping = LineMap(map_p_line=True)
    i, j = _write(mapping, 1.15)
    assert mapping.p_line[i, j] == lut.probability_u8(1, lut.FAR, False)

    # many hits: the far bin changes by hit count
    mapping = LineMap(map_p_line=True)
    line, valid = observation(1.15, hit=True)
    for _ in range(20):
        mapping.update(line, valid, (0.0, 0.0, 0.0))
    i, j = _cell(1.15)
    assert mapping.hits[i, j] == 20
    assert mapping.p_line[i, j] == lut.probability_u8(20, lut.FAR, False)
    assert mapping.p_line[i, j] != lut.probability_u8(1, lut.FAR, False)

    # a write made while the slope state is not flat uses the hill column
    mapping = LineMap(map_p_line=True)
    i, j = _write(mapping, 0.8, slope='deck')
    assert mapping.p_line[i, j] == lut.probability_u8(1, lut.MID, True)
    assert mapping.p_line[i, j] != lut.probability_u8(1, lut.MID, False)


def test_p_line_erases_with_the_line_and_accessor_stays_in_range():
    mapping = LineMap(map_p_line=True)
    i, j = _write(mapping, 0.4)
    assert mapping.line_probability(0.4, 0.0) > 0.0
    line, valid = observation(0.4, hit=False)
    mapping.update(line, valid, (0.0, 0.0, 0.0))
    assert mapping.grid[i, j] == 0
    assert mapping.p_line[i, j] == 0
    assert mapping.hits[i, j] == 0
    assert mapping.line_probability(0.4, 0.0) == 0.0

    mapping = LineMap(map_p_line=True)
    for distance in (0.4, 0.8, 1.15):
        _write(mapping, distance)
    values = mapping.p_line[mapping.grid > 0] / 255.0
    assert values.size and values.min() >= 0.0 and values.max() <= 1.0

    off = LineMap()
    assert off.p_line is None
    assert off.line_probability(0.4, 0.0) == 0.0


def test_p_line_off_is_bit_identical_and_codec_bytes_unchanged(tmp_path):
    head_map = _load_head(tmp_path, 'line_follower._line_map_head', MAP_PATH)
    head_codec = _load_head(tmp_path, 'line_follower.split._codec_head', CODEC_PATH)
    options = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3,
                   map_hill_elev=True)
    baseline = head_map.LineMap(**options)
    off = LineMap(**options)
    on = LineMap(**options, map_p_line=True)
    assert off.p_line is None and on.p_line is not None

    extent = None
    flat_rect = (C0 - 1, C0 - 1, 2, 2)
    for k in range(48):
        distance = 0.4 + 0.75 * (k % 8) / 7.0
        line, valid = observation(distance, hit=(k % 5 != 3))
        add_only = valid if k % 4 == 0 else None
        far = valid.copy() if k % 3 == 0 else None
        if far is not None:
            far[:vision.BH // 3] = 0
        slope = ('flat', 'flat', 'climb', 'deck', 'descent')[k % 5]
        pose = (0.0, 0.0, 0.0)
        rects = []
        for mapping in (baseline, off, on):
            rects.append(mapping.update(line, valid, pose, add_only=add_only,
                                        far_mask=far, slope=slope))
        assert rects[0] == rects[1] == rects[2]
        rect = rects[0]
        if rect is None:
            continue
        extent = codec.union(extent, rect)
        for layer in ('grid', 'seen', 'conf'):
            expected = getattr(baseline, layer)
            assert np.array_equal(getattr(off, layer), expected), (k, layer)
            assert np.array_equal(getattr(on, layer), expected), (k, 'on-' + layer)
        head_patch = head_codec.make_patch(baseline, rect)
        off_patch = codec.make_patch(off, rect)
        on_patch = codec.make_patch(on, rect)
        assert off_patch == head_patch, k
        assert on_patch == off_patch, k
        assert 'p_line' not in off_patch and set(off_patch) == set(head_patch)

    assert extent is not None
    for layer in ('grid', 'seen', 'conf'):
        assert np.array_equal(getattr(off, layer), getattr(baseline, layer)), layer
        assert np.array_equal(getattr(on, layer), getattr(baseline, layer)), 'on-' + layer
    assert codec.make_patch(off, extent, full=True) == head_codec.make_patch(baseline, extent, full=True)
    assert codec.make_patch(on, extent, full=True) == codec.make_patch(off, extent, full=True)


def test_p_line_does_not_change_grid_seen_conf_against_option_off():
    options = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3,
                   map_hill_elev=True, map_deck_far_confirm=1)
    off, on = LineMap(**options), LineMap(**options, map_p_line=True)
    for k in range(30):
        line, valid = observation(0.5 + 0.7 * (k % 6) / 5.0, hit=(k % 4 != 2))
        pose = (0.43, 0.0, 0.0)
        rects = [m.update(line, valid, pose, slope=('flat', 'climb', 'deck')[k % 3])
                 for m in (off, on)]
        assert rects[0] == rects[1]
        if rects[0] is not None:
            i0, j0, rows, cols = rects[0]
            win = np.s_[i0:i0 + rows, j0:j0 + cols]
            for layer in ('grid', 'seen', 'conf'):
                assert np.array_equal(getattr(off, layer)[win], getattr(on, layer)[win]), (k, layer)
    assert np.array_equal(off.grid, on.grid)
    assert np.array_equal(off.seen, on.seen)
    assert np.array_equal(off.conf, on.conf)
