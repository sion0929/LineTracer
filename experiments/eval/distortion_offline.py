#!/usr/bin/env python3
"""How much residual lens distortion the line detector tolerates (the checkerboard calibration of
the real IMX219 leaves some k1 error). Isaac validation frames (pinhole) are warped with a radial
distortion k1 (normalised coordinates, fx ~ 530 at 640x480) that perception does not undo, then the
V8 black-hat BEV mask is scored against the ground truth (precision / recall, 1-cell tolerance).

    LF_X_FAR=0.85 LF_Y_HALF=0.55 PYTHONPATH=src/line_follower python3 experiments/eval/distortion_offline.py
"""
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


def distort(bgr, k1):
    """Image a lens with radial k1 would give: output pixel (distorted) samples the pinhole image."""
    h, w = bgr.shape[:2]
    f, cx, cy = vision.FX, (w - 1) / 2.0, (h - 1) / 2.0
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    xd, yd = (xx - cx) / f, (yy - cy) / f
    xu, yu = xd.copy(), yd.copy()
    for _ in range(5):                                   # invert x_d = x_u (1 + k1 r_u^2)
        r2 = xu * xu + yu * yu
        xu, yu = xd / (1 + k1 * r2), yd / (1 + k1 * r2)
    return cv2.remap(bgr, xu * f + cx, yu * f + cy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def main():
    node = R.FakeNode({'rule.method': 'blackhat', 'rule.bh_kernel': 9, 'rule.bh_min': 30.0, 'rule.bh_rel': 0.25,
                       'rule.bh_kernel2': 0, 'rule.bh_edge_fill': 0})
    plug = make_perception('rule', node)
    files = []
    for mp in sorted(p.name for p in VAL.iterdir())[:20]:
        fl = [f for f in sorted((VAL / mp).glob('*.npz')) if R.level(np.load(f)['world_from_usd_camera'])]
        files += fl[::max(1, len(fl) // 8)][:8]
    ks = (0.0, -0.01, 0.01, -0.02, 0.02, -0.05, 0.05, -0.1)
    tot = {k: [0, 0, 0, 0] for k in ks}
    for f in files:
        z = np.load(f)
        bgr0 = z['rgb'][:, :, ::-1].copy()
        gt, valid = z['bev_mask'], z['bev_valid'] > 0
        for k in ks:
            bgr = bgr0 if k == 0 else distort(bgr0, k)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            s = R.score(plug.process(bgr, gray, 0.0, vision.X_FAR).line, gt, valid)
            tot[k] = [a + b for a, b in zip(tot[k], s)]
    print(f'{len(files)} frames, V8 black-hat, residual k1 not undone: precision / recall')
    for k in ks:
        t = tot[k]
        corner = (1 + k * ((320 / vision.FX) ** 2 + (240 / vision.FX) ** 2)) - 1
        print(f'k1 {k:+.2f} (image corner shift {100 * corner:+.1f} %): {t[0] / max(1, t[1]):.3f} / {t[2] / max(1, t[3]):.3f}')


if __name__ == '__main__':
    main()
