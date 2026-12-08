"""Opt-in 2026-12-08 metric camera-to-ground calibration YAML tests (no ROS, no camera)."""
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
import json
from line_follower import vision
print(json.dumps({
    'FX': vision.FX, 'CX': vision.CX, 'CY': vision.CY,
    'CAM_H': vision.CAM_H, 'CAM_X': vision.CAM_X,
    'MOUNT_PITCH': vision.MOUNT_PITCH, 'MOUNT_ROLL': vision.MOUNT_ROLL,
    'MOUNT_YAW': getattr(vision, 'MOUNT_YAW', None),
    'DIST': list(vision._DIST), 'CALIB_FILE': vision.CALIB_FILE,
}))
'''


def _run(extra_env):
    env = os.environ.copy()
    for key in ('LF_CAMERA_CALIB', 'LF_X_NEAR', 'LF_X_FAR', 'LF_Y_HALF'):
        env.pop(key, None)
    env.update(extra_env)
    env['PYTHONPATH'] = str(PKG_ROOT) + (
        os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    out = subprocess.check_output([sys.executable, '-c', CHECK], env=env, text=True)
    return json.loads(out)


def test_calib_real_1208_loads_cleanly_in_vision():
    calib_path = CONFIG / 'calib_real_1208.yaml'
    calib = yaml.safe_load(calib_path.read_text(encoding='utf-8'))
    values = _run({'LF_CAMERA_CALIB': str(calib_path)})
    expected = {
        'fx': 499.60165,
        'cx': 318.08724,
        'cy': 250.93945,
        'cam_h': 0.1143,
        'cam_x': 0.080,
        'pitch': 0.013273,
        'roll': -0.007146,
        'dist': [0.150301, -0.263672, -0.000922, 0.001680, 0.0],
    }
    vision_keys = {
        'fx': 'FX', 'cx': 'CX', 'cy': 'CY', 'cam_h': 'CAM_H',
        'cam_x': 'CAM_X', 'pitch': 'MOUNT_PITCH', 'roll': 'MOUNT_ROLL',
        'dist': 'DIST',
    }
    for key, want in expected.items():
        assert calib[key] == pytest.approx(want)
        assert values[vision_keys[key]] == pytest.approx(want)
    assert calib['yaw'] == pytest.approx(0.024367)
    if values['MOUNT_YAW'] is not None:
        assert values['MOUNT_YAW'] == pytest.approx(0.024367)
    assert math.degrees(math.radians(0.33) + calib['pitch']) == pytest.approx(1.0905, abs=1e-3)
    assert values['CALIB_FILE'] == str(calib_path)
