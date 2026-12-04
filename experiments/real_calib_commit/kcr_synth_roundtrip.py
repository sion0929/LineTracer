#!/usr/bin/env python3
"""Synthetic ground-grid round trip through the runtime camera path (KCR2 check).

Draw a 20 cm ground grid (lines at x = 0.4..1.2 m and y = -0.4..0.4 m) as it appears in the
distorted 640x480 camera image of the 12-05 calibration, then run the branch's runtime BEV
(undistort -> line_mask_blackhat, ROI crop on) and measure the grid spacing it returns.

Only numpy/cv2 plus this branch's vision module are used.  No bag, no ROS, no writes.
"""
import math
import os
from pathlib import Path

import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[2]
CALIB = ROOT / 'src/line_follower/config/calib_real_1205.yaml'
os.environ['LF_CAMERA_CALIB'] = str(CALIB)
os.environ['LF_X_NEAR'] = '0.350'
os.environ['LF_X_FAR'] = '1.3'
os.environ['LF_Y_HALF'] = '0.8'

from line_follower import vision as v  # noqa: E402

THETA_TRUE = math.radians(1.0715)                 # camera-to-floor angle seen on the floor
THETA_RT = v.MOUNT_PITCH + math.radians(0.391)    # what the runtime adds: rest body + mount
K = np.array([[v.FX, 0.0, v.CX], [0.0, v.FX, v.CY], [0.0, 0.0, 1.0]], np.float64)
D = np.array(v._DIST, np.float64)
S = 3            # supersample the sensor, then average down: the real camera downsizes 1640->640
KS = np.array([[v.FX * S, 0.0, v.CX * S], [0.0, v.FX * S, v.CY * S], [0.0, 0.0, 1.0]])



def distort(us, vs):
    """Ideal (level, rolled) pixel -> distorted raw-camera pixel for this lens."""
    us = np.asarray(us, np.float64).ravel()
    vs = np.asarray(vs, np.float64).ravel()
    xy = np.stack([(us - v.CX * S) / (v.FX * S), (vs - v.CY * S) / (v.FX * S), np.ones_like(us)], axis=1)
    proj, _ = cv2.projectPoints(xy.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), KS, D)
    return proj.reshape(-1, 2)


def ground_to_image_s(x, y, theta):
    """vision.ground_to_image at S x resolution (same geometry)."""
    xc = x - v.CAM_X
    zc = xc * math.cos(theta) - v.CAM_H * math.sin(theta)
    u = v.CX * S - v.FX * S * y / zc
    w = v.CY * S + v.FX * S * (xc * math.sin(theta) + v.CAM_H * math.cos(theta)) / zc
    c, s = math.cos(v.MOUNT_ROLL), math.sin(v.MOUNT_ROLL)
    du, dv = u - v.CX * S, w - v.CY * S
    return v.CX * S + c * du - s * dv, v.CY * S + s * du + c * dv


def strip_pixels(fixed, half, along, vertical):
    """Both edges of a 2*half-wide ground strip, projected to the distorted image."""
    vals = np.linspace(along[0], along[1], 500)
    if vertical:   # fixed y, x runs away from the robot
        a = (vals, np.full_like(vals, fixed - half))
        b = (vals, np.full_like(vals, fixed + half))
    else:          # fixed x, y runs across the robot
        a = (np.full_like(vals, fixed - half), vals)
        b = (np.full_like(vals, fixed + half), vals)
    pa = distort(*ground_to_image_s(*a, THETA_TRUE))
    pb = distort(*ground_to_image_s(*b, THETA_TRUE))
    poly = np.vstack([pa, pb[::-1]])
    poly = poly[np.isfinite(poly).all(axis=1)]
    return np.round(np.clip(poly, -20000, 20000)).astype(np.int32)


def render():
    img = np.full((v.H * S, v.W * S), 255, np.uint8)
    for x in (0.4, 0.6, 0.8, 1.0, 1.2):     # 2 cm painted line, not a constant pixel width
        cv2.fillPoly(img, [strip_pixels(x, 0.01, (-0.18, 0.18), vertical=False)], 0)
    for y in (-0.4, -0.2, 0.0, 0.2, 0.4):
        cv2.fillPoly(img, [strip_pixels(y, 0.01, (0.72, 1.25), vertical=True)], 0)
    return cv2.resize(img, (v.W, v.H), interpolation=cv2.INTER_AREA)


def centers(profile, coords):
    thr = 0.25 * float(profile.max())
    runs, start = [], None
    for i, val in enumerate(profile > thr):
        if val and start is None:
            start = i
        elif not val and start is not None:
            runs.append((start, i))
            start = None
    if start is not None:
        runs.append((start, len(profile)))
    out = []
    for a, b in runs:
        w = profile[a:b].astype(np.float64)
        idx = np.arange(a, b)
        out.append(float((w * idx).sum() / w.sum()))
    return np.array([coords[int(round(c))] for c in out])


def fit_period(vals, lo=0.15, hi=0.25):
    """Regular grid period that fits the detected seam centres best (sub-cell estimate)."""
    vals = np.sort(np.asarray(vals, np.float64))
    best = None
    for period in np.arange(lo, hi, 0.0001):
        k = np.round((vals - vals[0]) / period)
        off = float(np.mean(vals - k * period))
        rms = float(np.sqrt(np.mean((vals - k * period - off) ** 2)))
        if best is None or rms < best[0]:
            best = (rms, float(period))
    return None if best is None else best[1]


def main():
    raw = render()
    und = v.undistort(raw)
    line, valid = v.line_mask_blackhat(und, THETA_RT, v.X_FAR, kernel=9, min_diff=30.0, rel=0.25)
    # horizontal seams: x profile over |y| <= 0.2 m
    c0 = int(round((v.Y_HALF - 0.15) / v.RES))
    c1 = int(round((v.Y_HALF + 0.15) / v.RES))
    r = np.flatnonzero(line[:, c0:c1].sum(axis=1) > 0)
    hprof = np.zeros(v.BH)
    hprof[r] = line[r, c0:c1].sum(axis=1)
    xs = np.array([v.X_FAR - i * v.RES for i in range(v.BH)])
    xc = centers(hprof, xs)
    xc = xc[(xc > 0.38) & (xc < 1.22)]
    # vertical seams: y profile over 0.4 <= x <= 1.2 m
    r0 = int(round((v.X_FAR - 1.0) / v.RES))
    r1 = int(round((v.X_FAR - 0.8) / v.RES))
    vprof = np.zeros(v.BW)
    cols = np.flatnonzero(line[r0:r1].sum(axis=0) > 0)
    vprof[cols] = line[r0:r1, cols].sum(axis=0)
    ys = np.array([v.Y_HALF - i * v.RES for i in range(v.BW)])
    yc = centers(vprof, ys)
    yc = yc[(yc > -0.45) & (yc < 0.45)]

    hgap = np.diff(xc) * 100.0
    vgap = np.abs(np.diff(yc)) * 100.0
    print(f'calib={v.CALIB_FILE}')
    print(f'theta true={math.degrees(THETA_TRUE):.4f} deg runtime={math.degrees(THETA_RT):.4f} deg')
    print('horizontal seams x [m]:', ' '.join(f'{z:.3f}' for z in xc))
    print('horizontal spacing [cm]:', ' '.join(f'{z:.2f}' for z in hgap))
    print('vertical seams y [m]:', ' '.join(f'{z:.3f}' for z in yc))
    print('vertical spacing [cm]:', ' '.join(f'{z:.2f}' for z in vgap))
    ph = fit_period(xc) if len(xc) >= 3 else None
    pv = fit_period(yc) if len(yc) >= 3 else None
    allg = np.r_[hgap, vgap]
    ps = [z for z in (ph, pv) if z is not None]
    ok = len(ps) == 2 and all(abs(z * 100.0 - 20.0) <= 0.3 for z in ps)
    rng = f'min={allg.min():.2f}, max={allg.max():.2f}' if allg.size else 'no grid found'
    print(f'grid period fit: x={100 * ph:.2f} cm, y={100 * pv:.2f} cm' if ps else 'no period')
    print(f'grid 20.0 +/- 0.3 cm: {"PASS" if ok else "FAIL"} (n={allg.size}, {rng})')


if __name__ == '__main__':
    main()
