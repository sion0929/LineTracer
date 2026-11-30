import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import day1_check as D  # noqa: E402


def test_banding_finds_lamp_flicker_bands_and_ignores_a_line():
    rows = np.arange(480)[:, None]
    flat = np.full((480, 640), 150.0)
    flat[:, 300:310] = 40.0                                       # a dark line along the image
    banded = flat * (1.0 + 0.05 * np.sin(2 * math.pi * rows / 118.0))
    assert D.banding(flat) < 0.005
    assert 0.04 < D.banding(banded) < 0.06


def test_banding_ignores_a_line_across_the_view():
    rows = np.arange(480)[:, None]
    for h in (6, 10, 20):                                         # a 2 cm line 0.3-0.6 m ahead
        flat = np.full((480, 640), 150.0)
        flat[300:300 + h, :] = 50.0
        assert D.banding(flat) < 0.01, h
        banded = flat * (1.0 + 0.05 * np.sin(2 * math.pi * rows / 118.0))
        assert 0.04 < D.banding(banded) < 0.06, h


def test_imu_summary_recovers_rest_pitch_noise_drift_and_residual():
    rng = np.random.default_rng(0)
    t = np.arange(0, 20, 0.05)
    pitch = math.radians(0.5) + rng.normal(0, math.radians(0.2), len(t))
    yaw = math.radians(0.01) * t                                  # 0.6 deg/min
    ax = 9.81 * np.sin(pitch) + 0.08
    s = D.imu_summary(np.column_stack((t, pitch, yaw, ax)))
    assert abs(s['pitch_mean_deg'] - 0.5) < 0.03
    assert abs(s['pitch_std_deg'] - 0.2) < 0.03
    assert abs(s['acc_residual'] - 0.08) < 1e-6
    assert abs(s['yaw_drift_deg_min'] - 0.6) < 0.01
    assert s['n'] == 320
