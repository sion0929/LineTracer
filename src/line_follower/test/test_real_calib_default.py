"""The 12-05 real-camera calibration is the real-robot default (no ROS, no camera)."""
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
LAUNCH = PKG_ROOT / 'launch'

CHECK = r'''
import json
from line_follower import vision
print(json.dumps({
    'FX': vision.FX, 'CX': vision.CX, 'CY': vision.CY,
    'CAM_H': vision.CAM_H, 'CAM_X': vision.CAM_X, 'HFOV': vision.HFOV,
    'MOUNT_PITCH': vision.MOUNT_PITCH, 'MOUNT_ROLL': vision.MOUNT_ROLL,
    'DIST': list(vision._DIST), 'CALIB_FILE': vision.CALIB_FILE,
    'X_NEAR': vision.X_NEAR,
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


def test_new_calibration_yaml_matches_vision():
    calib_path = CONFIG / 'calib_real_1205.yaml'
    calib = yaml.safe_load(calib_path.read_text(encoding='utf-8'))
    values = _run({'LF_CAMERA_CALIB': str(calib_path)})
    assert values['FX'] == pytest.approx(calib['fx'])
    assert values['CX'] == pytest.approx(calib['cx'])
    assert values['CY'] == pytest.approx(calib['cy'])
    assert values['CAM_H'] == pytest.approx(calib['cam_h'])
    assert values['CAM_X'] == pytest.approx(calib['cam_x'])
    assert values['MOUNT_PITCH'] == pytest.approx(calib['pitch'])
    assert values['MOUNT_ROLL'] == pytest.approx(calib['roll'])
    assert values['DIST'] == pytest.approx(calib['dist'])
    assert values['CALIB_FILE'] == str(calib_path)


def test_no_calibration_keeps_the_simulator_defaults():
    values = _run({})
    assert values['FX'] == pytest.approx((640 / 2.0) / math.tan(1.085595 / 2.0))
    assert values['CX'] == pytest.approx(319.5)
    assert values['CY'] == pytest.approx(239.5)
    assert values['CAM_H'] == pytest.approx(0.103)
    assert values['CAM_X'] == pytest.approx(0.076)
    assert values['HFOV'] == pytest.approx(1.085595)
    assert values['MOUNT_PITCH'] == 0.0
    assert values['MOUNT_ROLL'] == 0.0
    assert values['DIST'] == []
    assert values['CALIB_FILE'] == ''
    assert values['X_NEAR'] == pytest.approx(0.31)


def test_robot_launch_defaults_to_the_new_calibration():
    text = (LAUNCH / 'robot.launch.py').read_text(encoding='utf-8')
    assert "DeclareLaunchArgument('camera_calib', default_value='calib_real_1205.yaml'" in text
    assert "DeclareLaunchArgument('x_near', default_value='0.350'" in text


def test_simulation_launches_do_not_set_camera_calib():
    for name in ('line_follower.launch.py', 'split.launch.py'):
        assert 'camera_calib' not in (LAUNCH / name).read_text(encoding='utf-8')


def test_old_calibration_is_kept_for_switching_back():
    old = CONFIG / 'calib_real_1204.yaml'
    assert old.is_file()
    assert yaml.safe_load(old.read_text(encoding='utf-8'))['fx'] == pytest.approx(541.0)
