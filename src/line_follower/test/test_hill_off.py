"""hill_off: one switch that skips every hill-only perception / map handling.

- False (or the parameter absent) must reproduce the existing behaviour bit for bit.
- True must always take the flat path: slope_state 'flat', elevation 0, no crest/ramp/deck view
  reduction and no hill map layers.
- hill_off_imu_proj keeps (True, default) or drops (False) the IMU pitch projection correction.

No ROS: a small fake node drives the real PerceptionStage and RulePerception.
"""
import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from line_follower import vision
from line_follower.perception import make_perception
from line_follower.perception.stage import REST_PITCH, PerceptionStage

DEG = math.pi / 180.0

BASE = dict(
    perception='rule', controller='rule', planner='rule',
    hill_off=False, hill_off_imu_proj=True,
    steady_rock=0.08, steady_pitch_deg=3.0, x_far_flat=1.3, x_far_unsteady=0.50,
    crest_guard=False, deck_crest_deg=1.0,
    x_far_slope=0.0, x_far_descent=0.0, descent_exit_guard=False,
    deck_xfar=0.0, deck_model='', deck_far_crossline=False,
    rise_cut_ds=0.0, rise_cut_s0=0.05, rise_cut_margin=0.0,
    x_far_climb=0.0, climb_up_len=0.44, view_switch='',
    hill_far_height=False, hill_far_equiv=1.3, hill_memory=False,
    far_add_unsteady=False, terrain_down_only=False, terrain_bend_z=0.0,
    terrain_hill=False, terrain_calib=False, x_far_terrain=0.50,
    imu_floor=False, imu_floor_min_h=0.008,
    far_band=False, far_split=0.85, far_model='', far_thin=0.0, far_add_only=True,
    crest_up_view=0.0, slope_y_half=0.0,
    hill_blackhat=False,
    obstacle_detect=False,
    scan_match=False, scan_gain=0.5, freeze_passed=False, freeze_radius=0.15,
    map_skip_pitch_deg=0.0, image_delay=0.0,
    map_mode='legacy', map_l_hit=0.85, map_l_miss=-0.4, map_l_min=-2.0, map_l_max=3.5,
    map_l_thresh=0.6, map_near_priority=True, map_near_margin=0, map_near_erase=0,
    map_far_confirm=3, map_far_conf=180, map_miss_confirm=0, map_edge_guard=0,
    map_far_miss_keep=0, map_path_map=False, map_planning_layer='raw', map_path_every=1,
    map_path_tiles=0, map_hill_elev=True, map_deck_far_confirm=0,
    map_obs_layers=False, map_obs_pending_max_age=0, map_p_line=False, map_noline=False,
    map_noline_weak_keep=False, use_path_map_node=False, perception_log='',
    elev_reset_after_m=0.0, restore_mode='path', near_scale=1.0,
    local_endpoint_every=0, camera_pitch_source='imu', rest_pitch_auto=False,
    rest_pitch_track_m=0.0, elev_deadband_deg=0.0,
)
# dotted ROS parameter names live as their own keys
BASE.update({
    'rule.method': 'blackhat', 'rule.shade_ratio': 0.0,
    'rule.bh_kernel': 9, 'rule.bh_min': 30.0, 'rule.bh_rel': 0.25,
    'rule.bh_kernel2': 0, 'rule.bh_edge_fill': 0,
    'rule.max_width_m': 0.0, 'rule.thick_cut_m': 0.0, 'rule.thin_open': 0,
    'obstacle.delta_e': 28.0, 'obstacle.min_radial_m': 0.15,
    'depth.model_path': '', 'depth.splat': '',
})

# parameters that make every hill branch eager. Used to prove hill_off skips them.
HILL_ON = dict(
    crest_guard=True, deck_crest_deg=1.0, x_far_slope=0.36, x_far_unsteady=0.50,
    deck_model='symmetric', deck_xfar=0.45, hill_memory=True, map_hill_elev=True,
    imu_floor=True, terrain_hill=True, terrain_bend_z=0.05, rise_cut_ds=0.1,
    x_far_climb=0.60, x_far_descent=0.60, view_switch='direct', hill_far_height=True,
    hill_blackhat=True, slope_y_half=0.25, crest_up_view=0.5, climb_up_len=0.44,
    deck_far_crossline=True, map_deck_far_confirm=1, map_skip_pitch_deg=1.0,
)


class _P:
    def __init__(self, v):
        self.value = v


class FakeNode:
    def __init__(self, params, pitch_deg=0.0):
        self.p = dict(params)
        self.pose = (0.0, 0.0, 0.0)
        self.travel = 0.0
        self.done = False
        self.rock = 0.0
        self.pitch_f = math.radians(pitch_deg)
        self.body_pitch = math.radians(pitch_deg)
        self.rest_pitch = REST_PITCH
        self.elev = 0.0
        self.slope_state = 'flat'
        self.on_deck = False
        self.rocking = False
        self.far_stats = [0, 0]
        self.obstacles = []
        self.last_obstacle = None
        self.last_observation = None
        self.restorer = None
        self.map = PerceptionStage.make_map(self)
        self.perception = make_perception('rule', self)

    # --- ROS parameter interface ------------------------------------------------
    def has_parameter(self, k):
        return k in self.p

    def get_parameter(self, k):
        return _P(self.p[k])

    def get_name(self):
        return 'follower_node'

    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)

    # --- pose / IMU -------------------------------------------------------------
    def pose_at(self, ts):
        return self.pose

    def body_pitch_at(self, ts):
        return self.body_pitch

    def pitch_at(self, ts):
        return self.body_pitch + vision.MOUNT_PITCH


def frame(gray, stamp=1.0):
    return SimpleNamespace(
        encoding='mono8', height=gray.shape[0], width=gray.shape[1], data=gray.tobytes(),
        header=SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp), nanosec=int((stamp % 1) * 1e9))))


def scene():
    """A bright mat with a dark line running away from the robot, near -> far."""
    gray = np.full((vision.H, vision.W), 190, np.uint8)
    for x in np.arange(0.32, 1.25, 0.01):
        u, v = vision.ground_to_image(float(x), 0.0, REST_PITCH + vision.MOUNT_PITCH)
        if 0 <= v < vision.H - 1 and 0 <= u < vision.W:
            gray[int(round(v)) - 1:int(round(v)) + 1, int(round(u)) - 2:int(round(u)) + 3] = 25
    return gray


def run(params, pitch_deg=0.0, frames=4):
    node = FakeNode(params, pitch_deg)
    st = PerceptionStage(node)
    gray = scene()
    cmds = []
    for k in range(frames):
        node.pose = (0.01 * k, 0.0, 0.0)
        node.travel = 0.01 * k
        st.process(frame(gray, 1.0 + 0.03 * k))
        cmds.append(node.last_observation)
    return node, st, cmds


def test_hill_off_absent_is_same_as_explicit_false():
    absent = dict(BASE)
    absent.pop('hill_off')
    absent.pop('hill_off_imu_proj')
    a, _, ca = run(absent)
    b, _, cb = run(BASE)
    for layer in ('grid', 'seen', 'conf', 'near'):
        assert np.array_equal(getattr(a.map, layer), getattr(b.map, layer)), layer
    assert (a.map.hill_line is None) == (b.map.hill_line is None)      # map_hill_elev unaffected here
    if a.map.hill_line is not None:
        assert np.array_equal(a.map.hill_line, b.map.hill_line)
    for oa, ob in zip(ca, cb):
        assert np.array_equal(oa.line, ob.line)
        assert np.array_equal(oa.valid, ob.valid)
        assert oa.pitch == pytest.approx(ob.pitch, abs=1e-12)


def test_hill_off_false_matches_explicit_hill_layer_behaviour():
    """With hill_off False every eager hill branch still runs (state machine, view cut, hill layer)."""
    p = dict(BASE)
    p.update(HILL_ON)
    node, _, cmds = run(p, pitch_deg=5.0)
    assert node.slope_state in ('climb', 'descent', 'flat')
    assert node.map.hill_line is not None
    # a slope frame cut the view to x_far_slope: the far cell row must be unseen
    row = int(round((vision.X_FAR - 0.8) / vision.RES))
    assert not cmds[-1].valid[row].any()


def test_hill_off_true_always_takes_flat_path():
    p = dict(BASE)
    p.update(HILL_ON)
    p['hill_off'] = True
    node, _, cmds = run(p, pitch_deg=5.0)
    assert node.slope_state == 'flat'
    assert node.elev == 0.0
    assert node.on_deck is False
    assert node.rocking is False
    assert node.map.hill_line is None                     # make_map dropped the hill layer
    # full flat view even though x_far_slope / crest_guard / deck are eager
    row = int(round((vision.X_FAR - 0.8) / vision.RES))
    assert cmds[-1].valid[row].any()
    assert node.map.grid.any()


def test_hill_off_imu_proj_switch():
    p = dict(BASE)
    p.update(HILL_ON)
    p['hill_off'] = True
    p['hill_off_imu_proj'] = True
    _, _, on = run(p, pitch_deg=5.0)
    assert on[-1].pitch == pytest.approx(math.radians(5.0) + vision.MOUNT_PITCH, abs=1e-9)

    p['hill_off_imu_proj'] = False
    _, _, off = run(p, pitch_deg=5.0)
    assert off[-1].pitch == pytest.approx(REST_PITCH + vision.MOUNT_PITCH, abs=1e-9)


def test_hill_off_false_still_uses_imu_pitch():
    p = dict(BASE)
    _, _, out = run(p, pitch_deg=5.0)
    assert out[-1].pitch == pytest.approx(math.radians(5.0) + vision.MOUNT_PITCH, abs=1e-9)


PARITY_COMMIT = 'e8e51267'          # main before the hill_off switch (perception V4)
ROOT = __import__('pathlib').Path(__file__).resolve().parents[3]

_PARITY = r'''
import hashlib, json, sys
import numpy as np
sys.path.insert(0, TEST_DIR)
import test_hill_off as T
node, _, cmds = T.run(dict(T.BASE))
def h(a):
    return hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()
out = {k: h(getattr(node.map, k)) for k in ('grid', 'seen', 'conf', 'near')}
out['obs'] = [h(c.line) + ':' + h(c.valid) for c in cmds]
print(json.dumps(out, sort_keys=True))
'''


def _stage_hashes(src_dir, tmp):
    """Run the same FakeNode scenario against the line_follower tree on `src_dir`."""
    import json
    import os
    import subprocess
    import sys
    script = tmp / 'parity.py'
    script.write_text('TEST_DIR = ' + repr(str(ROOT / 'src' / 'line_follower' / 'test')) + '\n' + _PARITY)
    env = dict(os.environ, PYTHONPATH=str(src_dir))
    q = subprocess.run([sys.executable, str(script)], env=env, cwd=str(tmp),
                       capture_output=True, text=True, timeout=300)
    assert q.returncode == 0, q.stderr[-2000:]
    return json.loads(q.stdout.strip().splitlines()[-1])


def test_hill_off_false_is_bit_identical_to_e8e51267(tmp_path):
    """hill_off False (the default) must run exactly the perception of the base commit."""
    import io
    import subprocess
    import tarfile
    cur = _stage_hashes(ROOT / 'src' / 'line_follower', tmp_path)
    p = subprocess.run(['git', 'archive', PARITY_COMMIT, 'src/line_follower/line_follower'],
                       cwd=str(ROOT), capture_output=True, timeout=60)
    if p.returncode != 0:
        pytest.skip(f'{PARITY_COMMIT} is not available in this repository')
    with tarfile.open(fileobj=io.BytesIO(p.stdout)) as t:
        t.extractall(tmp_path)
    old = _stage_hashes(tmp_path / 'src' / 'line_follower', tmp_path)
    assert cur == old, 'hill_off=False perception differs from e8e51267'
