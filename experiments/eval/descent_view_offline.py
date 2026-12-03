#!/usr/bin/env python3
"""How far ahead can the robot trust its view while DESCENDING a ramp?

V8 keeps only 0.36 m on a slope (x_far_slope), so a turn right after a descent is seen late.
On the descent the stage projects with the IMU floor model (imu_floor: the ramp under the wheels,
the level floor beyond at the integrated height). This scores that projection at longer ranges on
Isaac frames taken on descents (decoy1000 val + train, camera pitch < -3 deg; the test split is
left alone, rule R8). Ground truth: the map's painted ink at the place the map would write each
BEV cell (robot pose + the cell's offset, as LineMap.update does), so projection errors count.

Cases: view 0.36 (now) .. 1.3 m; true height / pitch, and height off by +-1 cm, pitch off by +-0.5 deg
(the real IMU). Detector: the hill path as configured (global threshold) and black-hat.

    PYTHONPATH=src/line_follower python3 experiments/eval/descent_view_offline.py [--max-frames 300]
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
from far_resolution_synth import ink_raster, lookup  # noqa: E402
from line_follower import terrain, vision  # noqa: E402

DATA = Path('/home/rvlab/isaac_datasets/26_robotprogramming/decoy1000')
SUITES = ROOT / 'experiments/worlds/suites'
REST = math.radians(0.33)
BANDS = [(0.31, 0.36), (0.36, 0.5), (0.5, 0.7), (0.7, 0.9), (0.9, 1.1), (1.1, 1.3)]
BH = dict(kernel=9, min_diff=30.0, rel=0.25)


def frames(limit, climb=False, *, data=DATA, suites=SUITES, splits=('val', 'train')):
    out = []
    for split in splits:
        for d in sorted((data / split).iterdir()):
            if not d.is_dir():
                continue
            meta = suites / f'decoy1000_{split}' / 'maps' / f'{d.name}.json'
            if not meta.exists():
                continue
            for f in sorted(d.glob('*.npz')):
                M = np.load(f)['world_from_usd_camera']
                fwd = -np.asarray(M)[:3, 2]
                deg = math.degrees(math.asin(max(-1.0, min(1.0, fwd[2]))))
                if (deg > 3.0) if climb else (deg < -3.0):
                    out.append((f, meta))
            if len(out) >= limit:
                return out[:limit]
    return out


def pose_of(M):
    M = np.asarray(M)
    fwd = -M[:3, 2]
    b = math.asin(max(-1.0, min(1.0, fwd[2])))
    yaw = math.atan2(fwd[1], fwd[0])
    cam = M[:3, 3]
    hor = vision.CAM_X * math.cos(b) - vision.CAM_H * math.sin(b)
    h = cam[2] - (vision.CAM_X * math.sin(b) + vision.CAM_H * math.cos(b))
    return cam[0] - hor * math.cos(yaw), cam[1] - hor * math.sin(yaw), yaw, b, h


def score(pred, gt, valid, tol):
    d = np.arange(-tol, tol + 1) ** 2
    k = np.uint8(np.add.outer(d, d) <= tol ** 2)
    p = (pred > 0) & valid
    g = gt & valid
    gd = cv2.dilate(g.astype(np.uint8), k) > 0
    pd = cv2.dilate(p.astype(np.uint8), k) > 0
    return int((p & gd).sum()), int(p.sum()), int((g & pd).sum()), int(g.sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--max-frames', type=int, default=300)
    ap.add_argument('--data', type=Path, default=DATA)
    ap.add_argument('--suites', type=Path, default=SUITES)
    ap.add_argument('--split', choices=('train', 'val', 'test'), action='append')
    ap.add_argument('--tol', type=int, default=1, help='match tolerance in cells (1 = 5 mm, 4 = 2 cm)')
    ap.add_argument('--climb', action='store_true', help='climbing frames (pitch > +3 deg) instead of descents')
    ap.add_argument('--small', action='store_true', help='smaller model errors: height +-0.5 cm, pitch +-0.25 deg')
    a = ap.parse_args()
    splits = a.split or ('val', 'train')
    fl = frames(a.max_frames, a.climb, data=a.data, suites=a.suites, splits=splits)
    if not fl:
        ap.error('no matching camera frames and map JSONs')
    cv2.setNumThreads(1)
    xs = [0.36, 0.5, 0.7, 0.9, 1.1, 1.3]
    errs = [('true', 0.0, 0.0), ('height +1 cm', 0.01, 0.0), ('height -1 cm', -0.01, 0.0),
            ('pitch +0.5 deg', 0.0, 0.5), ('pitch -0.5 deg', 0.0, -0.5)]
    if a.small:
        errs = [('true', 0.0, 0.0), ('height +0.5 cm', 0.005, 0.0), ('height -0.5 cm', -0.005, 0.0),
                ('pitch +0.25 deg', 0.0, 0.25), ('pitch -0.25 deg', 0.0, -0.25)]
    dets = [('threshold', None), ('black-hat', BH)]
    rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
    xr, yr = vision.bev_to_robot(cols + 0.0, rows + 0.0)
    xrow = np.round(vision.X_FAR - np.arange(vision.BH) * vision.RES, 8)
    tot = {}
    rasters = {}
    for f, meta in fl:
        if meta not in rasters:
            rasters = {meta: ink_raster(json.loads(meta.read_text()))}
        ink, _, org = rasters[meta]
        z = np.load(f)
        gray = cv2.cvtColor(z['rgb'][:, :, ::-1].copy(), cv2.COLOR_BGR2GRAY)
        px, py, yaw, b, h = pose_of(z['world_from_usd_camera'])
        c, s = math.cos(yaw), math.sin(yaw)
        gt = lookup(ink, org, px + c * xr - s * yr, py + s * xr + c * yr) > 0
        for en, dh, dp in errs:
            bb = b - REST + math.radians(dp)          # stage: body pitch at ts minus the rest pitch
            hh = h + dh
            cb, sb = math.cos(bb), math.sin(bb)

            def ground(q, hh=hh, cb=cb, sb=sb):
                return np.maximum(0.0, (-hh - q * sb) / cb)
            for dn, bh in dets:
                if en != 'true' and dn != 'threshold':
                    continue
                for xf in xs:
                    line, valid = terrain.line_mask_profile(gray, REST, ground, xf, blackhat=bh)
                    valid = valid > 0
                    for k, (lo, hi) in enumerate(BANDS):
                        if lo >= xf:
                            continue
                        v = valid & ((xrow >= lo) & (xrow < hi))[:, None]
                        sc = score(line, gt, v, a.tol)
                        t = tot.setdefault((en, dn, xf, k), [0, 0, 0, 0])
                        tot[(en, dn, xf, k)] = [p + q for p, q in zip(t, sc)]
    print(f'{len(fl)} Isaac {"climb" if a.climb else "descent"} frames ({" + ".join(splits)}), match tolerance {a.tol} cells ({a.tol * 5} mm). '
          'precision / recall per band (empty: beyond the view)')
    print('| model error | detector | view | ' + ' | '.join(f'{lo}-{hi} m' for lo, hi in BANDS) + ' |')
    print('|---|---|---|' + '---|' * len(BANDS))
    for en, _, _ in errs:
        for dn, _ in dets:
            for xf in xs:
                if (en, dn, xf, 0) not in tot:
                    continue
                cells = []
                for k in range(len(BANDS)):
                    t = tot.get((en, dn, xf, k))
                    cells.append(f'{t[0] / max(1, t[1]):.3f} / {t[2] / max(1, t[3]):.3f}' if t and t[3] else '')
                print(f'| {en} | {dn} | {xf} | ' + ' | '.join(cells) + ' |')


if __name__ == '__main__':
    main()
