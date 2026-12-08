"""Camera mount yaw (calib 'yaw' -> vision.MOUNT_YAW) and the 2026-12-09 mat calibration (no ROS, no camera)."""
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
CONFIG = PKG_ROOT / 'config'

CHECK = r'''
import json, math, os
from line_follower import vision as V
th = float(os.environ.get('THETA', '0.0'))
pts = [(0.4, 0.0), (0.7, 0.3), (1.0, -0.5), (1.1, 0.0)]
yaw = V.MOUNT_YAW
d = 0.9
axis = (V.CAM_X + d * math.cos(yaw), d * math.sin(yaw))     # a ground point on the yawed optical axis
print(json.dumps({
    'MOUNT_YAW': yaw, 'MOUNT_PITCH': V.MOUNT_PITCH, 'MOUNT_ROLL': V.MOUNT_ROLL, 'CX': V.CX,
    'uv': [list(V.ground_to_image(x, y, th)) for x, y in pts],
    'axis_u': V.ground_to_image(axis[0], axis[1], th)[0],
    'roi': list(V._roi_box(th, 1.1)),
}))
'''


def _run(extra_env):
    env = os.environ.copy()
    for key in ('LF_CAMERA_CALIB', 'LF_X_NEAR', 'LF_X_FAR', 'LF_Y_HALF'):
        env.pop(key, None)
    env.update(extra_env)
    env['PYTHONPATH'] = str(PKG_ROOT) + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    return json.loads(subprocess.check_output([sys.executable, '-c', CHECK], env=env, text=True))


def _calib(tmp_path, **kw):
    base = yaml.safe_load((CONFIG / 'calib_real_1208.yaml').read_text(encoding='utf-8'))
    base.update(kw)
    p = tmp_path / 'calib.yaml'
    p.write_text(yaml.safe_dump(base), encoding='utf-8')
    return str(p)


def test_default_has_no_yaw():
    assert _run({})['MOUNT_YAW'] == 0.0


def test_yaw_zero_is_bit_identical_to_no_yaw_key(tmp_path):
    no_key = yaml.safe_load((CONFIG / 'calib_real_1208.yaml').read_text(encoding='utf-8'))
    no_key.pop('yaw')
    p = tmp_path / 'noyaw.yaml'
    p.write_text(yaml.safe_dump(no_key), encoding='utf-8')
    a = _run({'LF_CAMERA_CALIB': str(p), 'LF_X_NEAR': '0.350', 'THETA': '0.019'})
    b = _run({'LF_CAMERA_CALIB': _calib(tmp_path, yaw=0.0), 'LF_X_NEAR': '0.350', 'THETA': '0.019'})
    assert a['uv'] == b['uv'] and a['roi'] == b['roi']


def test_yawed_optical_axis_projects_to_principal_column(tmp_path):
    v = _run({'LF_CAMERA_CALIB': _calib(tmp_path, yaw=0.03, roll=0.0), 'THETA': '0.02'})
    assert v['MOUNT_YAW'] == pytest.approx(0.03)
    assert v['axis_u'] == pytest.approx(v['CX'], abs=1e-6)


def test_positive_yaw_moves_straight_ahead_to_the_right(tmp_path):
    a = _run({'LF_CAMERA_CALIB': _calib(tmp_path, yaw=0.0, roll=0.0), 'THETA': '0.02'})
    b = _run({'LF_CAMERA_CALIB': _calib(tmp_path, yaw=0.03, roll=0.0), 'THETA': '0.02'})
    # camera turned left: a point straight ahead of the robot appears right of where it was
    assert b['uv'][3][0] > a['uv'][3][0] + 10.0


def test_calib_real_1209_mat_values():
    path = CONFIG / 'calib_real_1209_mat.yaml'
    calib = yaml.safe_load(path.read_text(encoding='utf-8'))
    v = _run({'LF_CAMERA_CALIB': str(path), 'LF_X_NEAR': '0.350'})
    assert v['MOUNT_YAW'] == pytest.approx(0.030020)
    assert math.degrees(v['MOUNT_YAW']) == pytest.approx(1.72, abs=0.005)
    assert v['MOUNT_PITCH'] == pytest.approx(0.020778)
    # +0.43 deg over the 2026-12-08 carpet calibration; roll and intrinsics unchanged
    ref = yaml.safe_load((CONFIG / 'calib_real_1208.yaml').read_text(encoding='utf-8'))
    assert math.degrees(calib['pitch'] - ref['pitch']) == pytest.approx(0.43, abs=0.005)
    for k in ('fx', 'cx', 'cy', 'dist', 'cam_h', 'cam_x', 'roll'):
        assert calib[k] == ref[k]
