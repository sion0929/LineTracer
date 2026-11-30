#!/usr/bin/env python3
"""How the line detector holds up under real-camera image defects (no robot needed).

Isaac validation frames (decoy1000/val, level frames) are degraded with sensor noise, motion blur,
exposure (gamma / gain), vignetting and JPEG loss, then the perception plugin's BEV line mask is
scored against the frame's ground-truth BEV mask (precision / recall with 1-cell tolerance, as
offline_recognition.py).

    PYTHONPATH=src/line_follower python3 experiments/eval/robustness_offline.py --maps 20 --frames 8
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'experiments/eval'))
import offline_recognition as R  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402

VAL = Path('/home/rvlab/isaac_datasets/26_robotprogramming/decoy1000/val')


def degrade(bgr, kind, level, rng):
    img = bgr.astype(np.float32)
    if kind == 'noise':
        img += rng.normal(0, level, img.shape)
    elif kind == 'blur':                       # horizontal motion blur while turning
        k = np.zeros((int(level), int(level)), np.float32)
        k[int(level) // 2, :] = 1.0 / int(level)
        img = cv2.filter2D(img, -1, k)
    elif kind == 'gamma':
        img = 255.0 * (img / 255.0) ** level
    elif kind == 'gain':
        img = img * level
    elif kind == 'vignette':
        h, w = img.shape[:2]
        yy, xx = np.mgrid[0:h, 0:w]
        r = np.hypot((xx - w / 2) / (w / 2), (yy - h / 2) / (h / 2))
        img = img * (1.0 - level * r ** 2)[..., None]
    elif kind == 'jpeg':
        ok, buf = cv2.imencode('.jpg', np.clip(img, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, int(level)])
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)
    return np.clip(img, 0, 255).astype(np.uint8)


CASES = [('clean', None), ('noise', 6), ('noise', 15), ('blur', 7), ('blur', 13), ('gamma', 0.6),
         ('gamma', 1.6), ('gain', 0.6), ('gain', 1.4), ('vignette', 0.35), ('jpeg', 30)]


def run(plugins, maps, frames, seed=0):
    rng = np.random.default_rng(seed)
    files = []
    for mp in sorted(p.name for p in VAL.iterdir())[:maps]:
        fl = [f for f in sorted((VAL / mp).glob('*.npz')) if R.level(np.load(f)['world_from_usd_camera'])]
        files += fl[::max(1, len(fl) // frames)][:frames]
    tot = {(n, c): [0, 0, 0, 0] for n, _ in plugins for c in CASES}
    for f in files:
        z = np.load(f)
        bgr0 = z['rgb'][:, :, ::-1].copy()
        gt, valid = z['bev_mask'], z['bev_valid'] > 0
        for case in CASES:
            bgr = bgr0 if case[0] == 'clean' else degrade(bgr0, case[0], case[1], rng)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            for n, plug in plugins:
                s = R.score(plug.process(bgr, gray, 0.0, vision.X_FAR).line, gt, valid)
                tot[(n, case)] = [a + b for a, b in zip(tot[(n, case)], s)]
    return tot, len(files)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--maps', type=int, default=20)
    ap.add_argument('--frames', type=int, default=8)
    a = ap.parse_args()
    plugins = [('rule', make_perception('rule', R.FakeNode({})))]
    tot, n = run(plugins, a.maps, a.frames)
    print(f'{n} frames')
    print('| case | ' + ' | '.join(f'{p} P / R' for p, _ in plugins) + ' |')
    for c in CASES:
        print(f'| {c[0]} {c[1] if c[1] is not None else ""} | ' + ' | '.join(
            f'{tot[(p, c)][0] / max(1, tot[(p, c)][1]):.3f} / {tot[(p, c)][2] / max(1, tot[(p, c)][3]):.3f}' for p, _ in plugins) + ' |')


if __name__ == '__main__':
    main()
