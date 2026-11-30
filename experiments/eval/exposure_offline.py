#!/usr/bin/env python3
"""Exposure choice for the real camera: motion blur (short exposure wins) against rolling-shutter
banding under mains-flicker light (exposure = a multiple of the flicker period wins).

IMX219 640x480 (fx ~ 530 px). Turning at w rad/s smears the image sideways by w * T * fx px.
Korean mains 60 Hz -> lamps flicker at 120 Hz (8.33 ms); the rolling shutter reads ~480 rows in
~33 ms, so the bands repeat every ~121 rows. Exposure T keeps a fraction |sinc(T / 8.33 ms)| of the
lamp's modulation depth m (T = 4 ms: 0.66, T = 8.33 ms: 0).

Isaac validation frames (decoy1000/val, level frames; their ground truth uses the 0.85 x 0.55 m view,
so run with LF_X_FAR=0.85 LF_Y_HALF=0.55), V8 black-hat detector, scored against the
ground-truth BEV mask (precision / recall, 1-cell tolerance, as offline_recognition.py).

    LF_X_FAR=0.85 LF_Y_HALF=0.55 PYTHONPATH=src/line_follower python3 experiments/eval/exposure_offline.py --maps 20 --frames 8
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
from robustness_offline import VAL  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402

FX, PERIOD_ROWS, FLICKER_MS = 530.0, 121.0, 1000.0 / 120.0


def sinc(x):
    return 1.0 if x == 0 else abs(math.sin(math.pi * x) / (math.pi * x))


def degrade(bgr, t_ms, w, depth, phase):
    img = bgr.astype(np.float32)
    n = int(round(w * t_ms * 1e-3 * FX))
    if n >= 2:
        k = np.zeros((n, n), np.float32)
        k[n // 2, :] = 1.0 / n
        img = cv2.filter2D(img, -1, k)
    a = 0.5 * depth * sinc(t_ms / FLICKER_MS)               # half of peak-to-peak
    if a > 0:
        rows = np.arange(img.shape[0], dtype=np.float32)
        img *= (1.0 + a * np.sin(2 * math.pi * rows / PERIOD_ROWS + phase))[:, None, None]
    return np.clip(img, 0, 255).astype(np.uint8)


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
    cases = [(t, w, m) for m in (0.0, 0.3, 1.0) for t in (2.0, 4.0, 8.33, 16.67) for w in (0.0, 1.0, 1.5)]
    rng = np.random.default_rng(0)
    tot = {c: [0, 0, 0, 0] for c in cases}
    for f in files:
        z = np.load(f)
        bgr0 = z['rgb'][:, :, ::-1].copy()
        gt, valid = z['bev_mask'], z['bev_valid'] > 0
        phase = rng.uniform(0, 2 * math.pi)
        for c in cases:
            bgr = degrade(bgr0, c[0], c[1], c[2], phase)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            s = R.score(plug.process(bgr, gray, 0.0, vision.X_FAR).line, gt, valid)
            tot[c] = [x + y for x, y in zip(tot[c], s)]
    print(f'{len(files)} frames, V8 black-hat; cells: precision / recall')
    print('| lamp depth m | exposure | still | turning 1.0 rad/s | turning 1.5 rad/s |')
    print('|---|---|---|---|---|')
    for m in (0.0, 0.3, 1.0):
        for t in (2.0, 4.0, 8.33, 16.67):
            row = [f'{tot[(t, w, m)][0] / max(1, tot[(t, w, m)][1]):.3f} / {tot[(t, w, m)][2] / max(1, tot[(t, w, m)][3]):.3f}'
                   for w in (0.0, 1.0, 1.5)]
            print(f'| {m} | {t} ms | ' + ' | '.join(row) + ' |')


if __name__ == '__main__':
    main()
