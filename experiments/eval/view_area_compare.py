#!/usr/bin/env python3
"""Figure: default view (81 % of the image) vs widest view (94 %, LF_X_NEAR 0.30, LF_VIEW_ERODE 3).

Picks the Isaac frame (decoy1000 val) where the widest view finds the most extra line cells, and
draws: camera image with the used area and detected line for both settings, and the ground
footprint seen from above (default area blue, extra area orange, line cells black).
    PYTHONPATH=src/line_follower python3 experiments/eval/view_area_compare.py --out fig.png
"""
import argparse
import importlib
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

DATA = Path('/home/rvlab/isaac_datasets/26_robotprogramming/decoy1000/val')
BH_ARGS = dict(kernel=9, min_diff=30.0, rel=0.25)
REST = math.radians(0.33)


def load_vision(x_near, erode):
    os.environ['LF_X_NEAR'] = str(x_near)
    os.environ['LF_VIEW_ERODE'] = str(erode)
    import line_follower.vision as V
    return importlib.reload(V)


def detect(V, gray):
    line, valid = V.line_mask_blackhat(gray, REST, **BH_ARGS)
    rows, cols = np.mgrid[0:V.BH, 0:V.BW]
    x, y = V.bev_to_robot(cols + 0.0, rows + 0.0)
    src = np.float32([V.ground_to_image(gx, gy, REST) for gx, gy in V._GP])
    m = cv2.getPerspectiveTransform(src, V._DST)
    img_mask = cv2.warpPerspective(valid, m, (gray.shape[1], gray.shape[0]),
                                   flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP)
    return x, y, valid > 0, line > 0, img_mask


def to_image(V, x, y):
    u, v = V.ground_to_image(x, y, REST)
    return np.asarray(u), np.asarray(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--scan', type=int, default=600)
    a = ap.parse_args()
    VA = load_vision(0.31, 7)
    A = {}
    files = sorted(DATA.glob('*/*.npz'))[:a.scan]
    grays = []
    for f in files:
        z = np.load(f)
        g = cv2.cvtColor(z['rgb'][:, :, ::-1].copy(), cv2.COLOR_BGR2GRAY)
        grays.append((f, z['rgb'][:, :, ::-1].copy(), g))
    resA = [detect(VA, g) for _, _, g in grays]
    VB = load_vision(0.30, 3)
    resB = [detect(VB, g) for _, _, g in grays]
    # extra line cells: B line cells whose ground point is outside A's valid area
    best, bi = -1, 0
    for k, ((xa, ya, va, la, _), (xb, yb, vb, lb, _)) in enumerate(zip(resA, resB)):
        ia = np.rint((VA.X_FAR - xb) / VA.RES).astype(int)
        inA = np.zeros_like(vb)
        ok = (ia >= 0) & (ia < va.shape[0])
        inA[ok] = va[ia[ok], np.broadcast_to(np.arange(VB.BW), vb.shape)[ok]]
        extra = int((lb & ~inA & (xb < 0.7)).sum())     # extra line found near the robot
        if extra > best:
            best, bi = extra, k
    f, bgr, gray = grays[bi]
    print('frame', f, 'extra line cells', best)
    panels = []
    stats = []
    for name, V, (x, y, val, lin, mask) in (('default: x_near 0.31 m, edge 7', VA, resA[bi]),
                                       ('widest: x_near 0.30 m, edge 3', VB, resB[bi])):
        img = bgr.copy()
        vf = V.ground_to_image(V.X_FAR, 0.0, REST)[1]
        below = np.zeros_like(mask)
        below[int(math.ceil(vf)):, :] = 255
        frac = (mask > 0).sum() / max(1, (below > 0).sum())
        stats.append(frac)
        tint = img.copy()
        tint[mask > 0] = (0.55 * tint[mask > 0] + 0.45 * np.array([235, 150, 40])).astype(np.uint8)
        img = tint
        cv2.line(img, (0, int(vf)), (img.shape[1], int(vf)), (0, 215, 255), 2)
        u, v = to_image(V, x[lin], y[lin])
        ok = (u >= 0) & (v >= 0) & (u < img.shape[1]) & (v < img.shape[0])
        for uu, vv in zip(u[ok][::3], v[ok][::3]):
            cv2.circle(img, (int(uu), int(vv)), 2, (40, 40, 230), -1)
        cv2.rectangle(img, (0, 0), (img.shape[1], 34), (255, 255, 255), -1)
        cv2.putText(img, f'{name}  -> {frac * 100:.0f} % of image below yellow', (8, 23),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 1, cv2.LINE_AA)
        panels.append(img)
    top = np.hstack(panels)
    # ground footprint, 1 px = 2.5 mm, robot axle at bottom centre
    S = 620
    W, H = top.shape[1], int(1.36 * 620) + 40
    g = np.full((H, W, 3), 250, np.uint8)
    ox, oy = W // 2, H - 30

    def P(x, y):
        return (np.rint(ox - y * S).astype(int), np.rint(oy - x * S).astype(int))
    xa, ya, va, la, _ = resA[bi]
    xb, yb, vb, lb, _ = resB[bi]
    for (x, y, sel, col) in ((xb, yb, vb, (60, 160, 245)), (xa, ya, va, (235, 170, 90))):
        c, r = P(x[sel], y[sel])
        ok = (c >= 0) & (r >= 0) & (c < W) & (r < H)
        g[r[ok], c[ok]] = col
    c, r = P(xb[lb], yb[lb])
    ok = (c >= 0) & (r >= 0) & (c < W) & (r < H)
    for cc, rr in zip(c[ok][::2], r[ok][::2]):
        cv2.circle(g, (int(cc), int(rr)), 2, (30, 30, 30), -1)
    c, r = P(xa[la], ya[la])
    ok = (c >= 0) & (r >= 0) & (c < W) & (r < H)
    for cc, rr in zip(c[ok][::2], r[ok][::2]):
        cv2.circle(g, (int(cc), int(rr)), 2, (40, 40, 230), -1)
    for d in (0.3, 0.5, 1.0, 1.3):
        cv2.ellipse(g, (ox, oy), (int(d * S), int(d * S)), 0, 180, 360, (180, 180, 180), 1, cv2.LINE_AA)
        cv2.putText(g, f'{d} m', (ox + int(d * S * 0.72), oy - int(d * S * 0.72)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (120, 120, 120), 1, cv2.LINE_AA)
    cv2.rectangle(g, (ox - 70, oy - 10), (ox + 70, oy + 25), (90, 90, 90), -1)
    cv2.putText(g, 'robot (axle)', (ox - 52, oy + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    leg = [((235, 170, 90), 'default view (both)'), ((60, 160, 245), 'extra with widest view'),
           ((40, 40, 230), 'line cells, default'), ((30, 30, 30), 'line cells, widest only')]
    for k, (col, t) in enumerate(leg):
        cv2.rectangle(g, (14, 14 + 24 * k), (30, 30 + 24 * k), col, -1)
        cv2.putText(g, t, (38, 28 + 24 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (30, 30, 30), 1, cv2.LINE_AA)
    cv2.putText(g, f'ground seen from above: widest view adds {best} line cells within 0.7 m', (14, H - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (30, 30, 30), 1, cv2.LINE_AA)
    cv2.imwrite(a.out, np.vstack([top, g]))


if __name__ == '__main__':
    main()
