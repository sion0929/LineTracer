"""The rule mask warps only the ROI crop and must match the old full-frame path inside the ROI."""
import math

import cv2
import numpy as np

from line_follower import vision as V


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
