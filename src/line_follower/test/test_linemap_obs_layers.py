"""Raw-map provenance follows accepted camera evidence."""
import importlib.util
import os
from time import perf_counter_ns

import cv2
import numpy as np
import pytest

from line_follower import vision
from line_follower.line_map import C0, RES, LineMap
from line_follower.perception.log import load
from test_linemap_far_confirm import observation


def test_deck_source_updates_on_flat_confirmation_and_hits_saturate():
    mapping = LineMap(map_obs_layers=True, map_hill_elev=True)
    pose = (0.0, 0.0, 0.0)
    x = 0.4
    line, valid = observation(x, hit=True)
    index = C0, C0 + round(x / RES)

    mapping.update(line, valid, pose, slope='deck')
    assert mapping.source(x, 0.0) == 3
    assert mapping.hits[index] == 1
    assert mapping.observation_hits(x, 0.0) == 1
    assert mapping.observation_age(x, 0.0) == 0
    initial_certainty = mapping.certainty(x, 0.0)

    mapping.update(np.zeros_like(line), valid, pose, slope='flat')
    assert mapping.source(x, 0.0) == 3
    assert mapping.observation_age(x, 0.0) == 1
    assert mapping.certainty(x, 0.0) < initial_certainty

    mapping.update(line, valid, pose, slope=0)
    assert mapping.source(x, 0.0) == 1
    assert mapping.hits[index] == 2
    assert mapping.observation_age(x, 0.0) == 0
    for _ in range(256):
        mapping.update(line, valid, pose, slope='flat')
    assert mapping.hits[index] == 255
    assert mapping.observation_hits(x, 0.0) == 255


def test_old_deck_sighting_does_not_become_fresh_when_clock_wraps():
    mapping = LineMap(map_obs_layers=True)
    pose = (0.0, 0.0, 0.0)
    x = 0.4
    line, valid = observation(x, hit=True)
    mapping.update(line, valid, pose, slope='deck', add_only=valid)
    recent = mapping.certainty(x, 0.0)
    other, other_valid = observation(0.6, hit=True)
    for _ in range(254):
        mapping.update(other, other_valid, pose, slope='descent')
    assert mapping.source(x, 0.0) == 3
    assert mapping.source(0.6, 0.0) == 4
    assert mapping.observation_age(x, 0.0) == 127
    assert mapping.certainty(x, 0.0) == recent * 0.5

    mapping.update(np.zeros_like(line), valid, pose)
    assert mapping.source(x, 0.0) == 0
    assert mapping.observation_age(x, 0.0) is None
    assert mapping.certainty(x, 0.0) == 0.0
    assert mapping.observation_hits(x, 0.0) == 0


def test_pending_is_visible_until_confirmation_or_miss():
    mapping = LineMap(map_obs_layers=True, map_near_priority=True, map_far_confirm=3)
    pose = (0.0, 0.0, 0.0)
    x = 1.2
    line, valid = observation(x, hit=True)
    mapping.update(line, valid, pose)
    assert mapping.pending(x, 0.0) == 1
    assert mapping.source(x, 0.0) == 0
    mapping.update(np.zeros_like(line), valid, pose)
    assert mapping.pending(x, 0.0) == 0
    for count in (1, 2, 0):
        mapping.update(line, valid, pose)
        assert mapping.pending(x, 0.0) == count
    assert mapping.source(x, 0.0) == 1
    assert mapping.hit(x, 0.0)


@pytest.mark.parametrize(('max_age', 'effective_age'), [(0, 3), (2, 2)])
def test_pending_expires_outside_view_without_resetting_confirmation(max_age, effective_age):
    mapping = LineMap(map_obs_layers=True, map_near_priority=True, map_far_confirm=3,
                      map_obs_pending_max_age=max_age)
    pose = (0.0, 0.0, 0.0)
    x = 1.2
    far, valid = observation(x, hit=True)
    other, other_valid = observation(0.4, hit=True)
    for _ in range(2):
        mapping.update(far, valid, pose)
    assert mapping.pending(x, 0.0) == 2
    assert mapping.pending_age(x, 0.0) == 0
    for elapsed in range(1, effective_age + 1):
        mapping.update(other, other_valid, pose)
        assert mapping.pending(x, 0.0) == 2
        assert mapping.pending_age(x, 0.0) == elapsed
    mapping.update(other, other_valid, pose)
    assert mapping.pending(x, 0.0) == 0
    assert mapping.pending_age(x, 0.0) is None
    index = C0, C0 + round(x / RES)
    assert mapping.pend[index] == 2
    mapping.update(far, valid, pose)
    assert mapping.pend[index] == 3
    assert mapping.pending(x, 0.0) == 0
    assert mapping.hit(x, 0.0)


def test_pending_stays_hidden_after_clock_wrap_until_reobserved():
    mapping = LineMap(map_obs_layers=True, map_near_priority=True, map_far_confirm=3)
    pose = (0.0, 0.0, 0.0)
    x = 1.2
    far, valid = observation(x, hit=True)
    other, other_valid = observation(0.4, hit=True)
    mapping.update(far, valid, pose)
    for _ in range(253):
        mapping.update(other, other_valid, pose)
    assert mapping.pending(x, 0.0) == 0
    assert mapping.pending_age(x, 0.0) is None
    mapping.update(far, valid, pose)
    assert mapping.pending(x, 0.0) == 2
    assert mapping.pending_age(x, 0.0) == 0


def test_disabled_observation_metadata_allocates_no_layers():
    mapping = LineMap(map_obs_layers=False)
    assert mapping.src is mapping.age is mapping.hits is None
    assert mapping.source(0.0, 0.0) == mapping.pending(0.0, 0.0) == 0
    assert mapping.observation_age(0.0, 0.0) is None
    assert mapping.certainty(0.0, 0.0) == 0.0


def test_logodds_pending_ends_when_far_gate_opens_before_line_threshold():
    mapping = LineMap(map_obs_layers=True, map_near_priority=True, map_far_confirm=3,
                      map_mode='logodds', map_l_thresh=2.0)
    x = 1.2
    line, valid = observation(x, hit=True)
    for count in (1, 2, 0, 0):
        mapping.update(line, valid, (0.0, 0.0, 0.0))
        assert mapping.pending(x, 0.0) == count
        assert mapping.observation_hits(x, 0.0) == 0
        assert not mapping.hit(x, 0.0)


def test_observation_layers_replay():
    """Check on/off parity against the pre-feature map and time both modes."""
    log_path = os.environ.get('LF_OBS_REPLAY_LOG')
    baseline_path = os.environ.get('LF_OBS_BASELINE')
    if not (log_path and baseline_path):
        pytest.skip('set LF_OBS_REPLAY_LOG and LF_OBS_BASELINE for recorded-log parity')
    spec = importlib.util.spec_from_file_location('line_follower._obs_baseline', baseline_path)
    baseline = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(baseline)

    meta, data = load(log_path)
    assert meta['grid']['shape'] == [vision.BH, vision.BW]
    frames = np.flatnonzero(data['used'])
    assert len(frames) > 0
    options = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_hill_elev=True)
    maps = (baseline.LineMap(**options), LineMap(**options),
            LineMap(**options, map_obs_layers=False), LineMap(**options, map_obs_layers=True))
    assert all(m.src is None and m.age is None and m.hits is None for m in maps[1:3])
    layers = ('grid', 'seen', 'conf', 'near', 'pend', 'miss', 'hill_line')
    timings = [[] for _ in maps]
    num_threads = cv2.getNumThreads()
    cv2.setNumThreads(1)
    try:
        for n, frame in enumerate(frames):
            line = data['line'][frame].astype(np.uint8) * 255
            valid = data['valid'][frame].astype(np.uint8) * 255
            pose = tuple(float(v) for v in data['pose'][frame])
            slope, elev = int(data['slope'][frame]), float(data['elev'][frame])
            rects = [None] * len(maps)
            # Rotate execution order to avoid giving one option the same cache position.
            for offset in range(len(maps)):
                i = (n + offset) % len(maps)
                start = perf_counter_ns()
                rects[i] = maps[i].update(line, valid, pose, slope=slope, elev=elev)
                timings[i].append((perf_counter_ns() - start) / 1e6)
            assert rects[1:] == rects[:1] * 3, frame
            if rects[0] is not None:
                y, x, height, width = rects[0]
                window = np.s_[y:y + height, x:x + width]
                for name in layers:
                    expected = getattr(maps[0], name)[window]
                    assert all(np.array_equal(getattr(m, name)[window], expected)
                               for m in maps[1:]), (frame, name)
        for name in layers:
            expected = getattr(maps[0], name)
            assert all(np.array_equal(getattr(m, name), expected) for m in maps[1:]), name
    finally:
        cv2.setNumThreads(num_threads)

    added_bytes = sum(getattr(maps[-1], name).nbytes for name in ('src', 'age', 'hits'))
    print(f'replay: {len(frames)} frames, {len(layers)} legacy layers match on/off, +{added_bytes} bytes')
    for label, samples in zip(('baseline', 'default', 'off', 'on'), timings):
        p50, p95 = np.percentile(samples, [50, 95])
        print(f'{label}: mean {np.mean(samples):.3f}, p50 {p50:.3f}, p95 {p95:.3f} ms/update')
