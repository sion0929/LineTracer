#!/usr/bin/env python3
"""Climbing a ramp: how far can the view reach if the ground ahead is modelled right?

Isaac climb frames (decoy1000 val + train, camera pitch > +3 deg). Ground models in the body frame:
  plane   the ramp plane continues (now; imu_floor gives this on a climb)
  oracle  the true ramp/deck/descent profile from the map JSON (upper bound)
  imu     ramp plane up to the crest, level deck beyond; the crest distance from the IMU/odom:
          ramp length L_up (prior, --up) minus the length already climbed (from the height
          gained / sin(slope)), deck length = L_up (symmetric hill, as deck_ground)
Scores precision / recall per range band (2 cm tolerance) with the black-hat detector.
Evaluation tool only.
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
import descent_view_offline as D  # noqa: E402
from far_resolution_synth import ink_raster, lookup  # noqa: E402
from line_follower import terrain, vision  # noqa: E402

BANDS = [(0.31, 0.4), (0.4, 0.5), (0.5, 0.7), (0.7, 0.9), (0.9, 1.1), (1.1, 1.3)]


def world_height(meta, wx, wy):
    z = np.zeros_like(wx)
    for r in meta.get('ramps', []) or []:
        c, s = math.cos(r['heading']), math.sin(r['heading'])
        u = (wx - r['x0']) * c + (wy - r['y0']) * s
        v = -(wx - r['x0']) * s + (wy - r['y0']) * c
        H = r['height_m']
        up, dk, dn = r['up'], r['deck'], r['down']
        zz = np.where(u < 0, 0, np.where(u < up, H * u / up, np.where(u < up + dk, H,
                      np.where(u < up + dk + dn, H * (1 - (u - up - dk) / dn), 0))))
        z = np.maximum(z, np.where(np.abs(v) <= 0.30, zz, 0))
    return z


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--max-frames', type=int, default=300)
    ap.add_argument('--tol', type=int, default=4)
    ap.add_argument('--up', type=float, default=0.44, help='ramp length prior for the imu model [m]')
    ap.add_argument('--dh', type=float, default=0.0, help='height error for the imu model [m]')
    ap.add_argument('--db', type=float, default=0.0, help='pitch error for the imu model [deg]')
    ap.add_argument('--models', default='plane,oracle,imu')
    a = ap.parse_args()
    fl = D.frames(a.max_frames, climb=True)
    xs_views = [0.9]
    rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
    xr, yr = vision.bev_to_robot(cols + 0.0, rows + 0.0)
    xrow = vision.X_FAR - np.arange(vision.BH) * vision.RES
    xq = np.linspace(0.0, 1.6, 161)
    tot = {}
    rasters = {}
    for f, mp in fl:
        meta = json.loads(mp.read_text())
        if mp not in rasters:
            rasters = {mp: ink_raster(meta)}
        ink, _, org = rasters[mp]
        z = np.load(f)
        gray = cv2.cvtColor(z['rgb'][:, :, ::-1].copy(), cv2.COLOR_BGR2GRAY)
        px, py, yaw, b, h = D.pose_of(z['world_from_usd_camera'])
        c, s = math.cos(yaw), math.sin(yaw)
        gt = lookup(ink, org, px + c * xr - s * yr, py + s * xr + c * yr) > 0
        cb, sb = math.cos(b), math.sin(b)
        # oracle profile: body x -> body z along the heading (two fixed-point passes)
        zb = np.zeros_like(xq)
        for _ in range(3):
            d = xq * cb - zb * sb                       # horizontal distance
            zw = world_height(meta, px + c * d, py + s * d)
            zb = (zw - h) * cb - d * sb
            zb = (zw - h - xq * sb) / cb
        oracle = lambda q, zb=zb: np.interp(q, xq, zb)
        # imu model: crest at L_up - climbed, deck level beyond for L_up, then down at the slope
        bi = b + math.radians(a.db)
        climbed = max(0.0, h + a.dh) / max(math.sin(bi), 1e-3)
        xc = max(0.0, a.up - climbed)
        tb = math.tan(bi)

        def imu(q, xc=xc, tb=tb, L=a.up):
            q = np.asarray(q, float)
            zz = -np.maximum(0.0, q - xc) * tb                     # deck: level in the world
            zz = zz - np.maximum(0.0, q - xc - L) * tb             # descent
            return zz
        plane = lambda q: np.zeros_like(np.asarray(q, float))
        for mn, model in [m for m in (('plane', plane), ('oracle', oracle), ('imu', imu)) if m[0] in a.models.split(',')]:
            for xf in xs_views:
                line, valid = terrain.line_mask_profile(gray, D.REST, model, xf, blackhat=D.BH)
                valid = valid > 0
                for k, (lo, hi) in enumerate(BANDS):
                    if lo >= xf:
                        continue
                    v = valid & ((xrow >= lo) & (xrow < hi))[:, None]
                    sc = D.score(line, gt, v, a.tol)
                    t = tot.setdefault((mn, xf, k), [0, 0, 0, 0])
                    tot[(mn, xf, k)] = [p + q for p, q in zip(t, sc)]
    print(f'{len(fl)} climb frames, tol {a.tol * 5} mm, black-hat. precision / recall per band')
    print('| model | view | ' + ' | '.join(f'{lo}-{hi}' for lo, hi in BANDS) + ' |')
    print('|---|---|' + '---|' * len(BANDS))
    for mn in a.models.split(','):
        for xf in xs_views:
            cells = []
            for k in range(len(BANDS)):
                t = tot.get((mn, xf, k))
                cells.append(f'{t[0] / max(1, t[1]):.2f} / {t[2] / max(1, t[3]):.2f}' if t and t[3] else '')
            print(f'| {mn} | {xf} | ' + ' | '.join(cells) + ' |')


if __name__ == '__main__':
    main()
