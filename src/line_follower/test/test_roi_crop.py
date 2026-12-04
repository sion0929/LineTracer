"""The rule mask warps only the ROI crop and must match the old full-frame path inside the ROI."""
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

from line_follower import vision as V

PKG_ROOT = Path(__file__).resolve().parents[1]
ROI_CHECK = r'''
import json, os
import cv2
import numpy as np
from line_follower import vision as V

theta = float(os.environ.get('THETA', '0.0187'))
x_max = float(os.environ.get('X_MAX', '1.0'))
scale = float(os.environ.get('SCALE', '1.0'))
rng = np.random.default_rng(3)
gray = rng.integers(0, 256, (V.H, V.W), dtype=np.uint8)
if V._DIST:
    gray = V.undistort(gray)
line_roi, valid_roi = V.line_mask_blackhat(gray, theta, x_max, scale=scale,
                                           kernel=9, min_diff=30.0, rel=0.25)
g = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale != 1.0 else gray
bev, valid_full = V.bev_warp(g, theta, x_max, scale)
line_full = V.blackhat_bev(bev, valid_full, 9, 30.0, 0.25)
cut = int((V.X_FAR - x_max) / V.RES) if x_max < V.X_FAR else 0
print(json.dumps(dict(
    valid_equal=bool(np.array_equal(valid_roi, valid_full)),
    line_equal=bool(np.array_equal(line_roi[cut:], line_full[cut:])),
    diff=int(np.count_nonzero(line_roi[cut:] != line_full[cut:])),
    roi_box=list(V._roi_box(theta, x_max)),
)))
'''


def _run_roi_check(extra_env):
    env = os.environ.copy()
    for key in ('LF_CAMERA_CALIB', 'LF_X_NEAR', 'LF_X_FAR', 'LF_Y_HALF'):
        env.pop(key, None)
    env.update(extra_env)
    env['PYTHONPATH'] = str(PKG_ROOT) + (
        os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    out = subprocess.check_output([sys.executable, '-c', ROI_CHECK], env=env, text=True)
    return json.loads(out)


def _scene():
    rng = np.random.default_rng(0)
    gray = np.full((V.H, V.W), 190, np.uint8)
    for _ in range(300):
        x, y = rng.uniform(0.32, 1.29), rng.uniform(-0.3, 0.3)
        u, v = V.ground_to_image(x, y, 0.02)
        cv2.circle(gray, (int(round(u)), int(round(v))), 1, int(rng.integers(150, 230)), -1)
    for x in np.arange(0.36, 1.28, 0.005):
        y = 0.10 + 0.05 * math.sin(x * 6)
        for dy in (-0.01, 0.0, 0.01):
            u, v = V.ground_to_image(x, y + dy, 0.02)
            cv2.circle(gray, (int(round(u)), int(round(v))), 1, 25, -1)
    return gray


def test_roi_crop_is_smaller_than_the_full_image():
    gray = _scene()
    u0, u1, v0, v1 = V._roi_box(0.02, 1.0)
    assert 0 <= u0 < u1 <= V.W and 0 <= v0 < v1 <= V.H
    assert v1 - v0 < V.H                      # the near rows outside the fixed view are dropped


def test_roi_blackhat_matches_the_full_frame_path_inside_the_roi():
    gray = _scene()
    theta, x_max = 0.02, 1.0
    line_roi, valid_roi = V.line_mask_blackhat(gray, theta, x_max, kernel=9, min_diff=30.0, rel=0.25)
    bev, valid_full = V.bev_warp(gray, theta, x_max)
    line_full = V.blackhat_bev(bev, valid_full, 9, 30.0, 0.25)
    cut = int((V.X_FAR - x_max) / V.RES)
    assert np.array_equal(valid_roi, valid_full)
    assert np.array_equal(line_roi[cut:], line_full[cut:])


def test_roi_threshold_matches_the_full_frame_path_inside_the_roi():
    gray = _scene()
    theta, x_max = 0.02, 1.0
    line_roi, valid_roi = V.line_mask(gray, theta, x_max)
    bev, valid_full = V.bev_warp(gray, theta, x_max)
    seen = valid_full > 0
    t = min(125.0, 0.62 * float(np.median(bev[seen])))
    line_full = ((bev < t) & seen).astype(np.uint8) * 255
    cut = int((V.X_FAR - x_max) / V.RES)
    assert np.array_equal(valid_roi, valid_full)
    assert np.array_equal(line_roi[cut:], line_full[cut:])


def test_roi_valid_mask_reaches_the_fixed_far_range():
    # G2: the reported view is the fixed x_far_flat, independent of body rocking.
    gray = np.full((V.H, V.W), 200, np.uint8)
    _, valid = V.line_mask_blackhat(gray, math.radians(2.0), 1.0)
    rows = np.flatnonzero(valid.any(axis=1))
    assert V.X_FAR - rows[0] * V.RES >= 1.0 - V.RES


def test_scaled_roi_crop_matches_full_warp():
    # 5-1: crop origin is aligned to the INTER_AREA reduction blocks, so crop->resize ==
    # resize->warp even when the projected v0 is odd.
    result = _run_roi_check({'SCALE': '0.5', 'X_MAX': '1.0'})
    assert result['valid_equal'], result
    assert result['line_equal'], result


def test_roi_behind_camera_falls_back_to_full_frame():
    # 5-2: X_NEAR below CAM_X makes the ROI box include ground behind the camera; the guard must
    # fall back to the whole frame so the result is identical to the full warp.
    result = _run_roi_check({'LF_X_NEAR': '0.10', 'X_MAX': '1.0'})
    assert result['roi_box'] == [0, V.W, 0, V.H], result
    assert result['valid_equal'], result
    assert result['line_equal'], result


def test_distorted_rolled_calibration_roi_matches_full_warp(tmp_path):
    # 5-3: with real intrinsics, distortion and roll the crop must still match the full warp.
    calib = tmp_path / 'calib_real.yaml'
    calib.write_text(
        'fx: 499.60165\n'
        'cx: 318.08724\n'
        'cy: 250.93945\n'
        'dist: [0.150301, -0.263672, -0.000922, 0.001680, 0.0]\n'
        'cam_h: 0.1141\n'
        'cam_x: 0.080\n'
        'pitch: 0.018701\n'
        'roll: -0.006789\n')
    result = _run_roi_check({'LF_CAMERA_CALIB': str(calib), 'X_MAX': '1.0'})
    assert result['valid_equal'], result
    assert result['line_equal'], result
