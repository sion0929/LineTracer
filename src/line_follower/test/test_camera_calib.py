"""Camera model overrides and the calibration tool (no ROS, no camera)."""
import importlib.util
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

from line_follower import vision

PKG_ROOT = Path(__file__).resolve().parents[1]


def _run_vision(extra_env):
    code = """
import json
import numpy as np
from line_follower import vision
img = np.zeros((vision.H, vision.W), np.uint8)
print(json.dumps({
    'FX': vision.FX, 'CX': vision.CX, 'CY': vision.CY,
    'CAM_H': vision.CAM_H, 'CAM_X': vision.CAM_X, 'HFOV': vision.HFOV,
    'MOUNT_PITCH': vision.MOUNT_PITCH, 'CALIB_FILE': vision.CALIB_FILE,
    'DIST': list(vision._DIST), 'same_object': vision.undistort(img) is img,
}))
"""
    env = os.environ.copy()
    env.pop('LF_CAMERA_CALIB', None)
    env.update(extra_env)
    env['PYTHONPATH'] = str(PKG_ROOT) + (
        os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    out = subprocess.check_output([sys.executable, '-c', code], env=env, text=True)
    return json.loads(out)


def test_defaults_without_calibration():
    values = _run_vision({})
    assert values['CAM_X'] == pytest.approx(0.076)
    assert values['CAM_H'] == pytest.approx(0.103)
    assert values['CX'] == pytest.approx(319.5)
    assert values['CY'] == pytest.approx(239.5)
    assert values['HFOV'] == pytest.approx(1.085595)
    assert values['FX'] == pytest.approx((640 / 2.0) / math.tan(1.085595 / 2.0))
    assert values['MOUNT_PITCH'] == 0.0
    assert values['CALIB_FILE'] == ''
    assert values['DIST'] == []
    assert values['same_object'] is True


def test_calibration_yaml_overrides_camera_model(tmp_path):
    calib = tmp_path / 'calib.yaml'
    calib.write_text(
        'fx: 500.0\n'
        'cx: 321.0\n'
        'cy: 240.5\n'
        'cam_h: 0.123\n'
        'cam_x: 0.05\n'
        'pitch: -0.07\n'
        'dist: [0.1, -0.2, 0.001, 0.002, 0.003]\n')
    values = _run_vision({'LF_CAMERA_CALIB': str(calib)})
    assert values['FX'] == pytest.approx(500.0)
    assert values['CX'] == pytest.approx(321.0)
    assert values['CY'] == pytest.approx(240.5)
    assert values['CAM_H'] == pytest.approx(0.123)
    assert values['CAM_X'] == pytest.approx(0.05)
    assert values['MOUNT_PITCH'] == pytest.approx(-0.07)
    assert values['HFOV'] == pytest.approx(2.0 * math.atan((640 / 2.0) / 500.0))
    assert values['CALIB_FILE'] == str(calib)
    assert values['DIST'] == pytest.approx([0.1, -0.2, 0.001, 0.002, 0.003])
    assert values['same_object'] is False


def _calibration_module():
    path = Path(__file__).resolve().parents[3] / 'experiments' / 'jetson' / 'calibrate_camera.py'
    spec = importlib.util.spec_from_file_location('calibrate_camera', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _project(x, y, theta, cam_h, cam_x):
    xc = x - cam_x
    zc = xc * math.cos(theta) - cam_h * math.sin(theta)
    u = vision.CX - vision.FX * y / zc
    v = vision.CY + vision.FX * (xc * math.sin(theta) + cam_h * math.cos(theta)) / zc
    return u, v


def _board_image(theta, cam_h=0.103, cam_x=0.076, board=(9, 6), square=0.025,
                 board_x=0.40, board_y=-0.10):
    cols, rows = board
    image = np.full((vision.H, vision.W), 128, np.uint8)
    for r in range(-1, rows):
        for c in range(-1, cols):
            corners = [(board_x + r * square, board_y + c * square),
                       (board_x + (r + 1) * square, board_y + c * square),
                       (board_x + (r + 1) * square, board_y + (c + 1) * square),
                       (board_x + r * square, board_y + (c + 1) * square)]
            poly = np.array([_project(x, y, theta, cam_h, cam_x) for x, y in corners])
            color = 20 if ((r + c) % 2 == 0) else 240
            cv2.fillPoly(image, [np.round(poly).astype(np.int32)], int(color))
    return image


@pytest.mark.parametrize('pitch', [0.0, -0.1])
def test_mount_estimation_on_a_synthetic_floor_board(pitch):
    module = _calibration_module()
    image = _board_image(pitch)
    calib = {'fx': vision.FX, 'cx': vision.CX, 'cy': vision.CY, 'dist': []}
    result = module.estimate_mount(image, calib, (9, 6), 0.025, 0.40, -0.10)
    assert result['cam_h'] == pytest.approx(0.103, abs=0.003)
    assert result['pitch'] == pytest.approx(pitch, abs=math.radians(0.5))
    assert result['cam_x'] == pytest.approx(0.076, abs=0.003)
