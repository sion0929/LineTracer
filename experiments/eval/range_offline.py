#!/usr/bin/env python3
"""Offline image tests over the WHOLE V8 view (0.31-1.3 m ahead, +-0.8 m), by distance band.

The stored ground truth of the Isaac validation frames (bev_mask) covers only the old 0.85 x +-0.55 m
view, so exposure_offline / distortion_offline / seam_offline never scored the far 0.85-1.3 m, where a
pixel covers the most ground. Here the ground truth is the frame's per-pixel line class warped with
the same plane projection as the detector (vision.bev_warp; with the old view it reproduces bev_mask
exactly, 1.0 cell agreement on 40 frames). Precision / recall with 1-cell tolerance per band of
distance ahead of the axle.

    PYTHONPATH=src/line_follower python3 experiments/eval/range_offline.py --maps 20 --frames 8
"""
import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'experiments/eval'))
import offline_recognition as R  # noqa: E402
from distortion_offline import distort  # noqa: E402
from exposure_offline import degrade as exposure  # noqa: E402
from robustness_offline import VAL  # noqa: E402
from seam_offline import TILE, seam_cover  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402

BANDS = [(0.31, 0.6), (0.6, 0.85), (0.85, 1.05), (1.05, 1.3)]


def wide_gt(z):
    bev, valid = vision.bev_warp((z['classes'] > 0).astype(np.uint8) * 255, 0.0)
    return bev > 127, valid > 0


def band_rows(lo, hi):
    rows = np.arange(vision.BH)
    x = vision.X_FAR - rows * vision.RES
    return (x >= lo) & (x < hi)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--maps', type=int, default=20)
    ap.add_argument('--frames', type=int, default=8)
    a = ap.parse_args()
    base = {'rule.method': 'blackhat', 'rule.bh_kernel': 9, 'rule.bh_min': 30.0, 'rule.bh_rel': 0.25,
            'rule.bh_kernel2': 0, 'rule.bh_edge_fill': 0}
    plugs = {'V8': make_perception('rule', R.FakeNode(base)),
             'V8+thin3': make_perception('rule', R.FakeNode(dict(base, **{'rule.thin_open': 3})))}
    files = []
    for mp in sorted(p.name for p in VAL.iterdir())[:a.maps]:
        fl = [f for f in sorted((VAL / mp).glob('*.npz')) if R.level(np.load(f)['world_from_usd_camera'])]
        files += fl[::max(1, len(fl) // a.frames)][:a.frames]
    cases = ['clean', 'noise 10', 'flicker 2 ms', 'turn 1.5 rad/s 16.7 ms', 'k1 -0.05', 'k1 +0.02',
             'seam 2 mm 0.6']
    rng = np.random.default_rng(0)
    rows = [band_rows(lo, hi) for lo, hi in BANDS]
    tot = {(c, p, b): [0, 0, 0, 0] for c in cases for p in plugs for b in range(len(BANDS))}
    for i, f in enumerate(files):
        z = np.load(f)
        bgr0 = z['rgb'][:, :, ::-1].copy()
        gt, valid = wide_gt(z)
        yaw = rng.normal(0, math.radians(3)) if i % 2 == 0 else rng.uniform(0, math.pi / 2)
        ox, oy = rng.uniform(0, TILE, 2)
        phase = rng.uniform(0, 2 * math.pi)
        for c in cases:
            if c == 'clean':
                bgr = bgr0
            elif c == 'noise 10':
                bgr = np.clip(bgr0 + rng.normal(0, 10, bgr0.shape), 0, 255).astype(np.uint8)
            elif c == 'flicker 2 ms':
                bgr = exposure(bgr0, 2.0, 0.0, 1.0, phase)
            elif c == 'turn 1.5 rad/s 16.7 ms':
                bgr = exposure(bgr0, 16.67, 1.5, 0.0, phase)
            elif c.startswith('k1'):
                bgr = distort(bgr0, float(c.split()[1]))
            else:
                cov = seam_cover(0.002, yaw, ox, oy)
                bgr = np.clip(bgr0.astype(np.float32) * (1.0 - 0.6 * cov)[:, :, None], 0, 255).astype(np.uint8)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            for p, plug in plugs.items():
                line = plug.process(bgr, gray, 0.0, vision.X_FAR).line
                for b, rr in enumerate(rows):
                    v = valid.copy()
                    v[~rr, :] = False
                    s = R.score(line, gt, v)
                    tot[(c, p, b)] = [x + y for x, y in zip(tot[(c, p, b)], s)]
    print(f'{len(files)} level frames, view {vision.X_FAR} x +-{vision.Y_HALF} m; precision / recall per band')
    print('| case | detector | ' + ' | '.join(f'{lo}-{hi} m' for lo, hi in BANDS) + ' |')
    print('|---|---|' + '---|' * len(BANDS))
    for c in cases:
        for p in plugs:
            cells = []
            for b in range(len(BANDS)):
                t = tot[(c, p, b)]
                cells.append(f'{t[0] / max(1, t[1]):.3f} / {t[2] / max(1, t[3]):.3f}')
            print(f'| {c} | {p} | ' + ' | '.join(cells) + ' |')


if __name__ == '__main__':
    main()
