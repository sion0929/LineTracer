"""Real-robot pose references: mount pitch is relative to the body, rest pitch from the IMU, roll."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from line_follower import vision
from line_follower.node_core import PoseEstimator


@pytest.mark.parametrize('blackhat', [None, {'kernel': 9, 'kernel2': 17, 'edge_fill': 2}])
@pytest.mark.parametrize('roll', [0., .02])
def test_shared_terrain_projection_matches_full_profiles(blackhat, roll, monkeypatch):
    from line_follower import terrain

    monkeypatch.setattr(vision, 'MOUNT_ROLL', roll)
    gray = np.random.default_rng(46).integers(15, 230, (vision.H, vision.W), dtype=np.uint8)
    prior = lambda xs: np.maximum(-.06, -.14 * np.maximum(0., xs - .42))
    legacy = lambda xs: np.maximum(-.06, -.14 * np.maximum(0., xs - .34))
    for profiles in ((prior, legacy), (legacy, legacy)):
        pair = terrain.line_mask_profile_pair(gray, .006, *profiles, .50, blackhat=blackhat)
        for result, profile in zip(pair, profiles):
            expected = terrain.line_mask_profile(gray, .006, profile, .50, blackhat=blackhat)
            for got, want in zip(result, expected):
                np.testing.assert_array_equal(got, want)


def _calibration_module():
    path = Path(__file__).resolve().parents[3] / 'experiments' / 'jetson' / 'calibrate_camera.py'
    spec = importlib.util.spec_from_file_location('calibrate_camera', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _project(x, y, theta, roll, cam_h=0.103, cam_x=0.076):
    xc = x - cam_x
    zc = xc * math.cos(theta) - cam_h * math.sin(theta)
    u = vision.CX - vision.FX * y / zc
    v = vision.CY + vision.FX * (xc * math.sin(theta) + cam_h * math.cos(theta)) / zc
    return vision.apply_roll(u, v, roll)


@pytest.mark.parametrize('roll_deg', [0.0, 0.7, -1.0])
def test_mount_stores_pitch_relative_to_the_body_and_roll(roll_deg, tmp_path, monkeypatch):
    """Robot standing with body pitch 0.33 deg, camera level relative to the body: the camera looks
    0.33 deg up relative to the ground. mount must store ~0 (body-relative) so that the node's
    IMU pitch + MOUNT_PITCH gives the ground pitch back, within 0.05 deg."""
    module = _calibration_module()
    body = math.radians(0.33)
    roll = math.radians(roll_deg)
    exact = np.array([_project(x, y, body, roll) for x, y, _ in module.board_points((9, 6), 0.025, 0.40, -0.10)],
                     np.float32)
    monkeypatch.setattr(module, 'find_corners', lambda gray, board: exact)
    import cv2
    image = tmp_path / 'board.png'
    cv2.imwrite(str(image), np.full((480, 640), 128, np.uint8))
    calib = tmp_path / 'calib.yaml'
    calib.write_text(f'fx: {vision.FX}\ncx: {vision.CX}\ncy: {vision.CY}\n')
    out = tmp_path / 'out.yaml'
    assert module.main(['mount', '--image', str(image), '--board-y', '-0.10', '--calib', str(calib),
                        '--out', str(out), '--body-pitch-deg', '0.33']) == 0
    data = module.load_calib(out)
    node_pitch = body + data['pitch']                    # node: IMU body pitch + MOUNT_PITCH
    assert math.degrees(abs(node_pitch - body)) < 0.05
    assert data['roll'] == pytest.approx(roll, abs=math.radians(0.05))


class _FakeNode(PoseEstimator):
    def __init__(self, params):
        self.params = params
        self.logs = []
        self.init_pose_state()

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params.get(name, 0.0))      # options not given: off

    def get_logger(self):
        return SimpleNamespace(info=self.logs.append, warning=self.logs.append)


def _imu(t, pitch):
    half = -pitch / 2.0                                   # on_imu: pitch = -asin(2(wy - zx))
    q = SimpleNamespace(w=math.cos(half), x=0.0, y=math.sin(half), z=0.0)
    return SimpleNamespace(orientation=q, angular_velocity=SimpleNamespace(y=0.0, z=0.0),
                           linear_acceleration=SimpleNamespace(x=0.0),
                           header=SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int((t % 1) * 1e9))))


def _odom(t, x):
    p = SimpleNamespace(position=SimpleNamespace(x=x, y=0.0), orientation=SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0))
    return SimpleNamespace(pose=SimpleNamespace(pose=p),
                           header=SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int((t % 1) * 1e9))))


def _drive(auto, bias_deg=0.5, metres=10.0):
    params = {'rest_pitch_auto': auto, 'imu_slip': False, 'climb_slip': 0.0, 'pose_sync_imu': False,
              'pose_sync_odom': False, 'elev_deadband_deg': 0.0}
    node = _FakeNode(params)
    pitch = math.radians(0.33 + bias_deg)                # this robot's IMU reads 0.5 deg more on the flat
    t = 0.0
    node.on_odom(_odom(t, 0.0))
    for _ in range(400):                                  # 20 s standing still at 20 Hz
        t += 0.05
        node.on_imu(_imu(t, pitch))
        node.on_odom(_odom(t, 0.0))
    x = 0.0
    while x < metres:                                     # then flat ground at 0.2 m/s
        t += 0.05
        x += 0.01
        node.on_imu(_imu(t, pitch))
        node.on_odom(_odom(t, x))
    return node


def test_rest_pitch_from_the_start_wait_keeps_the_flat_flat():
    node = _drive(auto=True)
    assert math.degrees(node.rest_pitch) == pytest.approx(0.83, abs=0.01)
    assert node.elev < 0.005
    assert any('rest pitch' in str(m) for m in node.logs)


def test_without_it_an_imu_bias_climbs_an_imaginary_hill():
    node = _drive(auto=False)
    assert node.elev > 0.05                               # 10 m x sin(0.5 deg) = 8.7 cm


def test_roll_zero_is_bit_identical():
    assert vision.apply_roll(100.0, 200.0, 0.0) == (100.0, 200.0)
    u, v = vision.apply_roll(vision.CX + 10.0, vision.CY, math.radians(90.0))
    assert u == pytest.approx(vision.CX) and v == pytest.approx(vision.CY + 10.0)


def _hill(level_reset):
    """Climb 7.8 deg, deck, descent, then 3 m flat; the IMU reads 1 deg high; elevation integrated
    with the node's 1.5 deg deadband. The ramps leave ~1.5 cm of false height behind."""
    from line_follower.perception.slope import SlopeTracker
    tracker = SlopeTracker(level_reset=level_reset)
    elev, bias, slope, band = 0.0, math.radians(1.0), math.radians(7.8), math.radians(1.5)
    states = []
    for p in [slope] * 44 + [0.0] * 44 + [-slope] * 44 + [0.0] * 300:     # 1 cm steps
        dp = p + bias
        elev = max(0.0, elev + 0.01 * math.sin(dp if abs(dp) >= band else 0.0))
        states.append(tracker.update(0.01, p + bias, elev))
        if tracker.elev_reset:
            elev, tracker.elev_reset = 0.0, False
    return states, elev


def test_level_after_descent_returns_to_the_floor():
    states, elev = _hill(0.3)
    assert 'deck' in states and 'descent' in states
    assert states[-1] == 'flat' and elev == 0.0


def test_without_the_reset_a_biased_imu_stays_on_the_hill():
    states, elev = _hill(0.0)
    assert states[-1] == 'descent' and elev > 0.01


def test_elevation_deadband_ignores_a_flat_bias():
    params = {'rest_pitch_auto': False, 'imu_slip': False, 'climb_slip': 0.0, 'pose_sync_imu': False,
              'pose_sync_odom': False, 'elev_deadband_deg': 1.5}
    node = _FakeNode(params)
    pitch = math.radians(0.33 + 0.5)
    t = 0.0
    node.on_odom(_odom(t, 0.0))
    x = 0.0
    while x < 10.0:
        t += 0.05
        x += 0.01
        node.on_imu(_imu(t, pitch))
        node.on_odom(_odom(t, x))
    assert node.elev < 0.001


def test_terrain_profile_blackhat_matches_the_plane_on_flat_ground():
    import cv2
    from line_follower import terrain
    img = np.full((vision.H, vision.W), 200, np.uint8)
    for x in np.arange(0.35, 1.25, 0.005):                         # a 2 cm line straight ahead
        for y in (-0.01, 0.0, 0.01):
            u, v = vision.ground_to_image(x, y, 0.0)
            cv2.circle(img, (int(round(u)), int(round(v))), 1, 30, -1)
    plane, valid_plane = vision.line_mask_blackhat(img, 0.0)
    prof, valid_prof = terrain.line_mask_profile(img, 0.0, lambda xs: np.zeros_like(xs),
                                                 blackhat=dict(kernel=9, min_diff=30.0, rel=0.25))
    both = (valid_plane > 0) & (valid_prof > 0)
    agree = ((plane > 0) == (prof > 0))[both].mean()
    assert agree > 0.995 and (prof > 0).sum() > 100


def _imu_acc(t, pitch_meas, acc_x):
    m = _imu(t, pitch_meas)
    m.linear_acceleration.x = acc_x
    return m


def _slip_drive(auto, max_s, metres=10.0):
    params = {'rest_pitch_auto': auto, 'imu_slip': True, 'imu_slip_thresh': 0.04, 'imu_slip_rate': 0.0,
              'imu_slip_k': 1.5, 'imu_slip_max_s': max_s, 'climb_slip': 0.0, 'pose_sync_imu': False,
              'pose_sync_odom': False, 'elev_deadband_deg': 0.0}
    node = _FakeNode(params)
    true_pitch = math.radians(0.33)
    meas = true_pitch + math.radians(0.5)                 # IMU attitude 0.5 deg high
    acc = 9.81 * math.sin(true_pitch)                     # the accelerometer feels the true tilt
    t, x = 0.0, 0.0
    node.on_odom(_odom(t, 0.0))
    for _ in range(400):                                  # 20 s standing (start hold)
        t += 0.05
        node.on_imu(_imu_acc(t, meas, acc))
        node.on_odom(_odom(t, 0.0))
    while x < metres:
        t += 0.05
        x += 0.01
        node.on_imu(_imu_acc(t, meas, acc))
        node.on_odom(_odom(t, x))
    return node


def test_biased_imu_freezes_the_odometry_without_the_fix():
    node = _slip_drive(auto=False, max_s=0.0)
    assert node.travel < 5.0                              # stuck 'slipping': the bug seen in Isaac


def test_accelerometer_residual_from_the_start_wait_keeps_the_odometry():
    node = _slip_drive(auto=True, max_s=0.0)
    assert node.travel == pytest.approx(10.0, abs=0.1)
    assert abs(node.acc_bias + 9.81 * math.sin(math.radians(0.5))) < 0.005


def test_slip_timeout_alone_keeps_the_odometry():
    node = _slip_drive(auto=False, max_s=0.5)
    assert node.travel > 8.5          # not frozen; ~12 % short at a full-rate 20 Hz IMU (the bias still drifts)
    both = _slip_drive(auto=True, max_s=0.5)          # the real-robot setting: residual + timeout
    assert both.travel == pytest.approx(10.0, abs=0.1)


def _track_drive(track, profile_deg, bias_deg=0.5, band=0.0):
    """No start wait. The IMU reads bias_deg high; profile: list of true pitches [deg] per 1 cm."""
    params = {'rest_pitch_auto': False, 'imu_slip': False, 'climb_slip': 0.0, 'pose_sync_imu': False,
              'pose_sync_odom': False, 'elev_deadband_deg': band, 'rest_pitch_track_m': track}
    node = _FakeNode(params)
    t, x = 0.0, 0.0
    node.on_odom(_odom(t, 0.0))
    rest_on_ramp = []
    for p in profile_deg:
        t += 0.05
        x += 0.01
        node.on_imu(_imu(t, math.radians(0.33 + p + bias_deg)))
        node.on_odom(_odom(t, x))
        if abs(p) > 5:
            rest_on_ramp.append(node.rest_pitch)
    return node, rest_on_ramp


def test_baseline_tracking_absorbs_an_imu_bias_without_a_start_wait():
    node, _ = _track_drive(1.0, [0.0] * 1000)             # 10 m flat
    assert math.degrees(node.rest_pitch) == pytest.approx(0.83, abs=0.03)
    assert node.elev < 0.01                               # ~0.5 deg x 1 m while it converges
    plain, _ = _track_drive(0.0, [0.0] * 1000)
    assert plain.elev > 0.05
    both, _ = _track_drive(1.0, [0.0] * 1000, band=1.5)   # with the deadband (robot.yaml): nothing
    assert both.elev == 0.0


def test_baseline_tracking_ignores_the_ramp():
    profile = [0.0] * 300 + [7.8] * 44 + [0.0] * 44 + [-7.8] * 44 + [0.0] * 300
    node, rest_on_ramp = _track_drive(1.0, profile)
    assert max(rest_on_ramp) - min(rest_on_ramp) < math.radians(0.05)   # frozen while on the ramp
    assert math.degrees(node.rest_pitch) == pytest.approx(0.83, abs=0.05)


def _rate_run(rate_hz, jitter_s, seed=0):
    """Pitch step 0 -> 4 deg and a forward push of 0.5 m/s^2 for 1 s, sampled at rate_hz with jitter."""
    import random
    rnd = random.Random(seed)
    node = _FakeNode({'imu_slip': True, 'imu_slip_k': 0.0, 'pose_sync_imu': False, 'pose_sync_odom': False})
    t, out = 10.0, {}
    while t < 12.0:
        t += 1.0 / rate_hz + rnd.uniform(-jitter_s, jitter_s)
        pitch = math.radians(4.0) if t >= 11.0 else 0.0
        acc = 0.5 + 9.81 * math.sin(pitch) if t < 11.0 else 9.81 * math.sin(pitch)
        node.on_imu(_imu_acc(t, pitch, acc))
        if 'f' not in out and t >= 11.3:
            out['f'] = node.pitch_f                       # 0.3 s after the step
    out['v'] = node.v_imu
    return out


def test_imu_filters_and_speed_do_not_depend_on_the_imu_rate():
    """Review 2026-11-28 21:00 (P3): with per-sample constants and a 50 ms dt cap, a 20 Hz IMU dropped
    two thirds of the speed integration. Filters and the cap now go by time."""
    ref = _rate_run(30.0, 0.0)
    for rate, jit in ((20.0, 0.010), (100.0, 0.002), (200.0, 0.001)):
        r = _rate_run(rate, jit)
        assert r['v'] == pytest.approx(ref['v'], abs=0.03)              # 0.5 m/s after 1 s of push
        assert math.degrees(r['f']) == pytest.approx(math.degrees(ref['f']), abs=0.35)
    assert ref['v'] == pytest.approx(0.5, abs=0.03)


def test_blackhat_edge_fill_ignores_the_floor_beyond_the_mat_edge():
    """V8 maps drew a false line along the mat edge: the dark floor beyond it reached into the view
    only as a thin strip at the far edge, and the median fill outside the view made it 'thin'."""
    import numpy as np
    from line_follower import vision as V
    bev = np.full((V.BH, V.BW), 170, np.uint8)            # bright mat
    valid = np.zeros_like(bev)
    valid[6:, :] = 255                                    # the view starts at row 6 (far edge)
    bev[:9, :] = 40                                       # dark floor: 3 rows seen inside the view
    bev[100:, 158:162] = 40                               # a real 2 cm line, along the driving direction
    old = V.blackhat_bev(bev, valid, edge_fill=0)
    new = V.blackhat_bev(bev, valid, edge_fill=1)
    assert old[6:9, 50:270].mean() > 200                  # median fill: the floor strip is a 'line'
    assert new[6:9, 50:270].mean() < 5                    # nearest fill: it is not
    assert new[120:180, 158:162].mean() > 200             # the real line is still found
    assert np.array_equal(old[20:], new[20:])             # nothing else changes


def test_thin_open_drops_tile_seams_and_keeps_the_line():
    """Tile joints (1-2 cells wide in the BEV) are not the 2 cm (4-cell) line."""
    import numpy as np
    from line_follower import vision as V
    m = np.zeros((V.BH, V.BW), np.uint8)
    m[:, 100] = 255                                        # a 1-cell seam along the view
    m[50, :] = 255                                         # a 1-cell seam across it
    m[:, 200:202] = 255                                    # a 2-cell seam
    m[:, 158:162] = 255                                    # the 2 cm line
    assert V.remove_thin(m, 0) is m and V.remove_thin(m, 1) is m
    out = V.remove_thin(m, 3)
    assert out[:48, 100].max() == 0 and out[53:, 100].max() == 0 and out[50, :97].max() == 0
    assert out[:48, 200:202].max() == 0 and out[53:, 200:202].max() == 0
    assert (out[:, 90:110] > 0).sum() <= 5                 # a seam crossing leaves at most a 5-cell '+'
    assert out[5:-5, 158:162].min() == 255


def test_hybrid_camera_pitch_follows_fast_changes_and_smooths_jitter():
    from line_follower import vision as V
    node = _FakeNode({'camera_pitch_source': 'hybrid'})
    t = 0.0
    for k in range(60):                                  # level, IMU angle jitter +-0.3 deg, gyro quiet
        t += 1.0 / 30
        node.on_imu(_imu(t, math.radians(0.3 if k % 2 else -0.3)))
    assert abs(node.pitch_at(t) - V.MOUNT_PITCH) < math.radians(0.15)        # smoothed
    m = _imu(t + 1.0 / 30, 0.0)                           # just off the descent: the body pitches up
    m.angular_velocity.y = -0.15
    node.pitch_f = math.radians(-2.5)                     # the filter still lags
    node.on_imu(m)
    node.pitch_f = math.radians(-2.5)
    assert abs(node.pitch_at(t + 1.0 / 30) - V.MOUNT_PITCH) < math.radians(0.05)   # raw (level), as 'imu'


def test_crest_guard_flags_a_tipped_frame_before_the_filter_follows():
    """Isaac tile maps: over the deck -> descent crest the raw pitch is -5.5 / -7.8 deg while the
    filtered pitch is still -0.7 deg; those frames drew a false straight line to the view's end."""
    from line_follower.perception.stage import tipped
    rest = math.radians(0.33)
    assert tipped(math.radians(-7.8), rest, math.radians(-0.7), 3.0)          # crest frame
    assert tipped(math.radians(7.4), rest, math.radians(1.0), 3.0)            # foot of a climb
    assert not tipped(math.radians(-7.8), rest, math.radians(-5.0), 3.0)      # on the ramp: hill state has it
    assert not tipped(math.radians(1.5), rest, math.radians(0.3), 3.0)        # flat ground jitter


def test_level_pitch_matches_pitch_f_at_simulator_rest():
    from line_follower.perception.stage import REST_PITCH, level_pitch
    node = SimpleNamespace(pitch_f=math.radians(4.2), rest_pitch=REST_PITCH)
    assert level_pitch(node) == node.pitch_f
    unset = SimpleNamespace(pitch_f=math.radians(-2.0))
    assert level_pitch(unset) == unset.pitch_f


def test_biased_imu_hill_recovers_flat_with_level_pitch():
    from line_follower.perception.slope import SlopeTracker
    from line_follower.perception.stage import REST_PITCH, level_pitch

    rest = REST_PITCH + math.radians(1.6)                # IMU reads 1.6 deg high on the flat
    profile = ([math.radians(7.8)] * 44 + [0.0] * 44 + [math.radians(-7.8)] * 44 + [0.0] * 300)
    band = math.radians(1.5)

    def run(fn):
        tracker = SlopeTracker(level_reset=0.3)
        elev, states = 0.0, []
        for true_p in profile:
            meas = true_p + rest
            dp = meas - rest
            elev = max(0.0, elev + 0.01 * math.sin(dp if abs(dp) >= band else 0.0))
            states.append(tracker.update(0.01, fn(meas), elev))
            if tracker.elev_reset:
                elev, tracker.elev_reset = 0.0, False
        return states, elev

    raw_states, _ = run(lambda meas: meas)               # the unfixed filtered pitch
    assert raw_states[-1] != 'flat'

    states, elev = run(lambda meas: level_pitch(SimpleNamespace(pitch_f=meas, rest_pitch=rest)))
    assert 'deck' in states and 'descent' in states
    assert states[-1] == 'flat' and elev == 0.0

    node = _FakeNode({'camera_pitch_source': 'lowpass'})
    node.rest_pitch = rest
    node.pitch_f = rest
    node.imu = [(0.0, 0.0)]
    assert node.pitch_at(0.0) == node.pitch_f + vision.MOUNT_PITCH
    slip_node = _FakeNode({'climb_slip': 0.5})
    slip_node.rest_pitch = rest
    slip_node.pitch_f = rest
    slip_node.on_odom(_odom(0.0, 0.0))
    slip_node.on_odom(_odom(0.05, 0.01))
    assert slip_node.travel == pytest.approx(0.01)       # flat: climb_slip does not bite


class _ParamNode:
    def __init__(self, params):
        self.params = params

    def has_parameter(self, name):
        return name in self.params

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])


def test_shape_filters_preserves_when_off_and_drops_thin_seams():
    from line_follower.perception.stage import _shape_filters

    mask = np.zeros((40, 40), np.uint8)
    mask[18:22, :] = 255                                 # the 4-cell (2 cm) line
    mask[:16, 30] = 255                                  # a 1-cell tile seam

    no_params = _ParamNode({})
    assert _shape_filters(no_params, mask) is mask
    off = _ParamNode({'rule.max_width_m': 0.0, 'rule.thick_cut_m': 0.0, 'rule.thin_open': 0})
    assert _shape_filters(off, mask) is mask

    thin = _shape_filters(_ParamNode({'rule.thin_open': 3}), mask)
    assert thin[:16, 30].sum() == 0                      # seam removed
    assert (thin[18:22, :] > 0).all()                    # line stays


def test_log_settings_includes_x_near_and_view_erode():
    from line_follower.node_core import log_settings

    node = _FakeNode({})
    log_settings(node)
    text = ' '.join(node.logs)
    assert 'x_near=' in text and 'view_erode=' in text
