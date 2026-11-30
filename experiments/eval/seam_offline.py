#!/usr/bin/env python3
"""Tile seams: the official course is 15 x 15 tiles of 22 cm. If the real tiles show their joints
(a gap, a dark edge), the camera sees a 22 cm grid of thin dark lines that Isaac never rendered.
This draws such a grid on Isaac validation frames and scores the V8 black-hat detector against
the ground-truth BEV mask (precision / recall, 1-cell tolerance, as exposure_offline.py), with an
optional thin-mark opening in the BEV (a candidate fix: marks thinner than the 2 cm line go).

Seam: width w [mm] on the ground, darkness d (the seam keeps 1 - d of the mat brightness), drawn
with 4 x 4 supersampling per pixel through the level camera model of vision.py. The grid is
aligned with the robot heading (+-3 deg) in half the frames and at a random angle in the rest.

    LF_X_FAR=0.85 LF_Y_HALF=0.55 PYTHONPATH=src/line_follower python3 experiments/eval/seam_offline.py --maps 20 --frames 8
"""
import argparse
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'experiments/eval'))
import offline_recognition as R  # noqa: E402
from robustness_offline import VAL  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402

TILE, SS = 0.22, 4


def ground_of_pixels():
    """Robot-frame ground (x, y) of every 1/SS sub-pixel below the horizon (level camera)."""
    o = (np.arange(SS) + 0.5) / SS - 0.5
    v = np.arange(vision.H)[:, None, None, None] + o[None, None, :, None]
    u = np.arange(vision.W)[None, :, None, None] + o[None, None, None, :]
    dv = np.maximum(v - vision.CY, 1e-3)
    xc = vision.FX * vision.CAM_H / dv
    x = vision.CAM_X + xc + 0.0 * u
    y = -(u - vision.CX) * xc / vision.FX
    below = (v - vision.CY) > 0.5
    return x, y, below


GX, GY, BELOW = ground_of_pixels()


def seam_cover(w_m, yaw, ox, oy):
    """Fraction of each pixel covered by the seam grid (0..1)."""
    c, s = math.cos(yaw), math.sin(yaw)
    a = c * GX + s * GY + ox
    b = -s * GX + c * GY + oy
    da = np.abs((a + TILE / 2) % TILE - TILE / 2)
    db = np.abs((b + TILE / 2) % TILE - TILE / 2)
    on = ((da < w_m / 2) | (db < w_m / 2)) & BELOW
    return on.mean(axis=(2, 3)).astype(np.float32)


def thin_open(line, k):
    if k <= 1:
        return line
    return cv2.morphologyEx(line, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--maps', type=int, default=20)
    ap.add_argument('--frames', type=int, default=8)
    a = ap.parse_args()
    node = R.FakeNode({'rule.method': 'blackhat', 'rule.bh_kernel': 9, 'rule.bh_min': 30.0, 'rule.bh_rel': 0.25,
                       'rule.bh_kernel2': 0, 'rule.bh_edge_fill': 0})
    plug = make_perception('rule', node)
    files = []
    for mp in sorted(p.name for p in VAL.iterdir())[:a.maps]:
        fl = [f for f in sorted((VAL / mp).glob('*.npz')) if R.level(np.load(f)['world_from_usd_camera'])]
        files += fl[::max(1, len(fl) // a.frames)][:a.frames]
    seams = [(0.0, 0.0)] + [(w, d) for w in (0.001, 0.002, 0.004) for d in (0.3, 0.6)]
    opens = tuple(int(k) for k in os.environ.get("SEAM_OPENS", "1,3").split(","))
    rng = np.random.default_rng(0)
    tot = {(sm, k): [0, 0, 0, 0] for sm in seams for k in opens}
    for i, f in enumerate(files):
        z = np.load(f)
        bgr0 = z['rgb'][:, :, ::-1].astype(np.float32)
        gt, valid = z['bev_mask'], z['bev_valid'] > 0
        yaw = rng.normal(0, math.radians(3)) if i % 2 == 0 else rng.uniform(0, math.pi / 2)
        ox, oy = rng.uniform(0, TILE, 2)
        for sm in seams:
            if sm[0] > 0:
                cov = seam_cover(sm[0], yaw, ox, oy)
                bgr = np.clip(bgr0 * (1.0 - sm[1] * cov)[:, :, None], 0, 255).astype(np.uint8)
            else:
                bgr = bgr0.astype(np.uint8)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            line = plug.process(bgr, gray, 0.0, vision.X_FAR).line
            for k in opens:
                s = R.score(thin_open(line, k), gt, valid)
                tot[(sm, k)] = [x + y for x, y in zip(tot[(sm, k)], s)]
    print(f'{len(files)} level frames, V8 black-hat, BEV {vision.X_FAR} x +-{vision.Y_HALF} m; precision / recall')
    print('| seam width | darkness | ' + ' | '.join('V8' if k == 1 else f'V8 + opening {k} cells' for k in opens) + ' |')
    print('|---|---|' + '---|' * len(opens))
    for sm in seams:
        row = []
        for k in opens:
            t = tot[(sm, k)]
            row.append(f'{t[0] / max(1, t[1]):.3f} / {t[2] / max(1, t[3]):.3f}')
        label = 'none | -' if sm[0] == 0 else f'{sm[0] * 1000:.0f} mm | {sm[1]}'
        print(f'| {label} | ' + ' | '.join(row) + ' |')


if __name__ == '__main__':
    main()
