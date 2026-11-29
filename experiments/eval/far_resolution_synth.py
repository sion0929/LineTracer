#!/usr/bin/env python3
"""Would a sharper / higher-resolution / higher camera see the far lines? A synthetic renderer.

Isaac frames are 640 x 480 and Isaac cannot be re-rendered at other resolutions while its two lanes
drive, so the same scenes are drawn here: the camera poses of the Isaac validation frames
(decoy1000/val, level frames) over their maps' painted lines (ground_truth ink, 2 cm wide, 1 mm
raster), mat / line grey from the Isaac frames (mat ~219, line ~89), floor beyond the mat 160 (Isaac floor, measured).
Each pixel integrates its area (supersampled), then an optical blur fixed in ANGLE (sigma given in
640-px units, so a 1280 image gets twice the pixels), then sensor noise (sigma 3 grey levels).

V8 detector (black-hat on the BEV, 5 mm cells) scored against the exact BEV ground truth (the ink
sampled at the cell centres), 1-cell tolerance, per distance band and per line orientation.

Cases: resolution 640 / 1280 (BEV warped straight from the 1280 image) / 1280 area-resized to 640,
camera height, optical blur, a vertical unsharp mask (software sharpening), sensor noise.

    PYTHONPATH=src/line_follower python3 experiments/eval/far_resolution_synth.py --maps 20 --frames 8
"""
import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'experiments/eval'))
import offline_recognition as R  # noqa: E402
import perception_map_eval as pme  # noqa: E402
from robustness_offline import VAL  # noqa: E402
from line_follower import vision  # noqa: E402

MAPS = ROOT / 'experiments/worlds/suites/decoy1000_val/maps'
MM = 0.001
MAT, LINE, FLOOR, NOISE = 219.0, 89.0, 160.0, 3.0
BANDS = [(0.31, 0.6), (0.6, 0.85), (0.85, 1.05), (1.05, 1.3)]


def ink_raster(meta):
    ink, _, _ = pme.ground_truth(meta)
    x0, y0, x1, y1 = meta.get('mat_bounds', [0, 0, 3.3, 3.3])
    pad = 0.5
    org = (x0 - pad, y0 - pad)
    w, h = int((x1 - x0 + 2 * pad) / MM), int((y1 - y0 + 2 * pad) / MM)
    img = np.zeros((h, w), np.uint8)
    width = int(round(meta.get('line_width_m', 0.02) / MM))
    for a, b in ink:
        pa = (int(round((a[0] - org[0]) / MM)), int(round((a[1] - org[1]) / MM)))
        pb = (int(round((b[0] - org[0]) / MM)), int(round((b[1] - org[1]) / MM)))
        cv2.line(img, pa, pb, 255, width)
    mat = np.zeros((h, w), np.uint8)
    mat[int(pad / MM):int((pad + y1 - y0) / MM), int(pad / MM):int((pad + x1 - x0) / MM)] = 255
    return img, mat, org


def lookup(r, org, X, Y):
    j = np.clip(((X - org[0]) / MM).astype(np.int64), 0, r.shape[1] - 1)
    i = np.clip(((Y - org[1]) / MM).astype(np.int64), 0, r.shape[0] - 1)
    return r[i, j]


def robot_pose(M):
    M = np.asarray(M)
    fwd = -M[:3, 2]
    yaw = math.atan2(fwd[1], fwd[0])
    cam = M[:3, 3]
    return cam[0] - vision.CAM_X * math.cos(yaw), cam[1] - vision.CAM_X * math.sin(yaw), yaw


def vertical_sharpen(img, amount, sigma=1.0):
    """Unsharp mask along the image columns only (the far lines across the view are blurred
    vertically: a row there covers 2-3 cm of ground)."""
    f = img.astype(np.float32)
    soft = cv2.GaussianBlur(f, (1, 0), sigmaX=0.01, sigmaY=sigma)
    return np.clip(f + amount * (f - soft), 0, 255).astype(np.uint8)


def render(raster, pose, scale, h, blur, rng, ss=3, noise=NOISE):
    ink, mat, org = raster
    W, H = int(vision.W * scale), int(vision.H * scale)
    f, cx, cy = vision.FX * scale, vision.CX * scale, vision.CY * scale
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    o = (np.arange(ss) + 0.5) / ss - 0.5
    out = np.zeros((H, W), np.float32)
    for dv in o:
        for du in o:
            v = np.arange(H)[:, None] + dv
            u = np.arange(W)[None, :] + du
            dn = (v - cy) / f                                  # level camera: ray down per unit forward
            below = dn > 1e-4
            xc = np.where(below, h / np.maximum(dn, 1e-4), 1e3)
            yr = -(u - cx) / f * xc
            xr = vision.CAM_X + xc
            X = px + c * xr - s * yr
            Y = py + s * xr + c * yr
            g = np.where(lookup(mat, org, X, Y) > 0, MAT, FLOOR)
            g = np.where(lookup(ink, org, X, Y) > 0, LINE, g)
            out += np.where(below, g, 150.0) / (ss * ss)
    if blur > 0:
        out = cv2.GaussianBlur(out, (0, 0), blur * scale)
    out += rng.normal(0, noise, out.shape)
    return np.clip(out, 0, 255).astype(np.uint8)


def gt_bev(raster, pose):
    ink, _, org = raster
    rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
    xr, yr = vision.bev_to_robot(cols + 0.0, rows + 0.0)
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return lookup(ink, org, px + c * xr - s * yr, py + s * xr + c * yr) > 0


def detect(gray, scale):
    bev, valid = vision.bev_warp(gray, 0.0, vision.X_FAR, scale)
    return vision.blackhat_bev(bev, valid, 9, 30.0, 0.25), valid > 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--maps', type=int, default=20)
    ap.add_argument('--frames', type=int, default=8)
    ap.add_argument('--only', nargs='*', default=[], help='run only the cases whose name contains one of these')
    a = ap.parse_args()
    # (name, image scale, camera height, optical blur [640 px], 1280 area-resized to 640, vertical
    # unsharp amount, sensor noise)
    cases = [('640, blur 0.7', 1.0, 0.103, 0.7, False, 0.0, NOISE), ('640, blur 1.5', 1.0, 0.103, 1.5, False, 0.0, NOISE),
             ('640, blur 0.3', 1.0, 0.103, 0.3, False, 0.0, NOISE),
             ('1280 -> 640 area, blur 0.7', 2.0, 0.103, 0.7, True, 0.0, NOISE),
             ('1280 native BEV, blur 0.7', 2.0, 0.103, 0.7, False, 0.0, NOISE),
             ('640, camera 0.15 m, blur 0.7', 1.0, 0.15, 0.7, False, 0.0, NOISE),
             ('640, camera 0.20 m, blur 0.7', 1.0, 0.20, 0.7, False, 0.0, NOISE),
             ('1280 native, camera 0.15 m, blur 0.7', 2.0, 0.15, 0.7, False, 0.0, NOISE),
             ('640, blur 0.7, vertical sharpen 1.0', 1.0, 0.103, 0.7, False, 1.0, NOISE),
             ('640, blur 0.7, vertical sharpen 2.0', 1.0, 0.103, 0.7, False, 2.0, NOISE),
             ('640, blur 1.5, vertical sharpen 2.0', 1.0, 0.103, 1.5, False, 2.0, NOISE),
             ('640, blur 0.7, noise 8', 1.0, 0.103, 0.7, False, 0.0, 8.0),
             ('640, blur 0.7, noise 8, vertical sharpen 2.0', 1.0, 0.103, 0.7, False, 2.0, 8.0)]
    if a.only:
        cases = [c for c in cases if any(k in c[0] for k in a.only)]
    rng = np.random.default_rng(0)
    rows_x = vision.X_FAR - np.arange(vision.BH) * vision.RES
    tot = {(c[0], b, o): [0, 0, 0, 0] for c in cases for b in range(len(BANDS)) for o in range(3)}
    n = 0
    h0 = vision.CAM_H
    for mp in sorted(p.name for p in VAL.iterdir())[:a.maps]:
        meta = json.loads((MAPS / f'{mp}.json').read_text())
        raster = ink_raster(meta)
        fl = [f for f in sorted((VAL / mp).glob('*.npz')) if R.level(np.load(f)['world_from_usd_camera'])]
        for f in fl[::max(1, len(fl) // a.frames)][:a.frames]:
            pose = robot_pose(np.load(f)['world_from_usd_camera'])
            gt = gt_bev(raster, pose)
            gs = cv2.GaussianBlur(gt.astype(np.float32), (9, 9), 2.0)
            ang = np.degrees(np.arctan2(np.abs(cv2.Sobel(gs, cv2.CV_32F, 0, 1)), np.abs(cv2.Sobel(gs, cv2.CV_32F, 1, 0))))
            orient = np.digitize(ang, [30, 60])                 # 0 along, 1 oblique, 2 across
            n += 1
            for name, scale, h, blur, area, sharpen, noise in cases:
                vision.CAM_H = h
                try:
                    img = render(raster, pose, scale, h, blur, rng, noise=noise)
                    if sharpen > 0:
                        img = vertical_sharpen(img, sharpen)
                    if area:
                        img = cv2.resize(img, (vision.W, vision.H), interpolation=cv2.INTER_AREA)
                        line, valid = detect(img, 1.0)
                    else:
                        line, valid = detect(img, scale)
                finally:
                    vision.CAM_H = h0
                pd = cv2.dilate(line, np.ones((3, 3), np.uint8)) > 0
                gd = cv2.dilate(gt.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
                p = (line > 0) & valid
                for b, (lo, hi) in enumerate(BANDS):
                    rr = ((rows_x >= lo) & (rows_x < hi))[:, None] & valid
                    for o in range(3):
                        g = gt & rr & (orient == o)
                        t = tot[(name, b, o)]
                        t[2] += int((g & pd).sum())
                        t[3] += int(g.sum())
                        if o == 0:                              # precision over the whole band (all orientations)
                            t[0] += int((p & rr & gd).sum())
                            t[1] += int((p & rr).sum())
    print(f'{n} poses of Isaac val frames, synthetic render; per band: precision / recall (recall along / across)')
    print('| case | ' + ' | '.join(f'{lo}-{hi} m' for lo, hi in BANDS) + ' |')
    print('|---|' + '---|' * len(BANDS))
    for c in cases:
        cells = []
        for b in range(len(BANDS)):
            t0, t2 = tot[(c[0], b, 0)], tot[(c[0], b, 2)]
            rec = sum(tot[(c[0], b, o)][2] for o in range(3)) / max(1, sum(tot[(c[0], b, o)][3] for o in range(3)))
            cells.append(f'{t0[0] / max(1, t0[1]):.3f} / {rec:.3f} ({t0[2] / max(1, t0[3]):.2f} / {t2[2] / max(1, t2[3]):.2f})')
        print(f'| {c[0]} | ' + ' | '.join(cells) + ' |')


if __name__ == '__main__':
    main()
