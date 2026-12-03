#!/usr/bin/env python3
"""Offline score of the camera obstacle detector (perception/obstacle.py) on Isaac obstacle runs.

Each run needs camera.mp4 (--video-every 1), perception_log and result.json (map JSON with
'obstacles'). For every k-th used frame it runs the detector on the camera frame and compares with
the ground-truth boxes (map JSON, placed with the logged pose):
  box recall      frames where a box footprint lies in the view (>= 40 cells within x 0.31-1.2 m):
                  detected if a predicted footprint cell is within 4 cm of it
  contact error   nearest predicted range minus the box's true nearest range [m]
  false frames    frames with no box within 1.5 m whose prediction has >= 200 cells on the mat
  false line      line-mask cells within 0.35 m of a box that are not ink (2 cm): without masking,
                  and after removing the 'occluded' cells
Evaluation tool only (uses the map ground truth).

    PYTHONPATH=src/line_follower python3 experiments/eval/obstacle_eval.py RUN [RUN ...] [--every 3]
"""
import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from far_resolution_synth import ink_raster, lookup  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.perception import obstacle as OB  # noqa: E402
from line_follower.perception.log import load  # noqa: E402


def box_mask(boxes, X, Y, grow=0.0):
    m = np.zeros(X.shape, bool)
    for b in boxes:
        bx, by, yaw = b['pose'][0], b['pose'][1], b['pose'][5]
        c, s = math.cos(yaw), math.sin(yaw)
        u = (X - bx) * c + (Y - by) * s
        v = -(X - bx) * s + (Y - by) * c
        m |= (np.abs(u) <= b['size'][0] / 2 + grow) & (np.abs(v) <= b['size'][1] / 2 + grow)
    return m


def run_one(run, every, kw, stats):
    res = json.loads((Path(run) / 'result.json').read_text())
    meta = json.loads(Path(res['map']).read_text())
    boxes = meta.get('obstacles') or []
    ink, mat, org = ink_raster(meta)
    ink_tol = cv2.dilate(ink, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31)))   # 1.5 cm (1 mm raster) + line half
    _, d = load(Path(run) / 'perception_log')
    cap = cv2.VideoCapture(str(Path(run) / 'camera.mp4'))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    nvid = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    bh, bw = d['valid'].shape[1:]
    rows, cols = np.mgrid[0:bh, 0:bw]
    xr, yr = vision.bev_to_robot(cols + 0.5, rows + 0.5)
    rng = np.hypot(xr - vision.CAM_X, yr)
    x0, y0, x1, y1 = meta.get('mat_bounds', [0, 0, 3.3, 3.3])
    used = np.nonzero(d['used'])[0][::every]
    sp = meta['start_pose']
    p0 = d['pose'][np.nonzero(d['used'])[0][0]]
    rel = ((sp[0], sp[1], sp[5]) if math.hypot(p0[0] - sp[0], p0[1] - sp[1]) > 0.3
           and math.hypot(p0[0], p0[1]) < 0.3 else None)
    cur, frame = -1, None
    for fi in used:
        k = int(round(float(d['t'][fi]) * fps))
        if k >= nvid:
            break
        if k < cur:
            continue
        while cur < k:
            ok, frame = cap.read()
            cur += 1
            if not ok:
                return
        bgr = cv2.resize(frame, (vision.W, vision.H))
        px, py, th = (float(v) for v in d['pose'][fi])
        if rel:                                   # replay runs log odom relative to the start pose
            sx, sy, syaw = rel
            cs, sn = math.cos(syaw), math.sin(syaw)
            px, py, th = sx + cs * px - sn * py, sy + sn * px + cs * py, th + syaw
        c, s = math.cos(th), math.sin(th)
        X = px + c * xr - s * yr
        Y = py + s * xr + c * yr
        valid = (d['valid'][fi] * 255).astype(np.uint8)
        line = d['line'][fi] > 0
        obst, occl, _ = OB.detect(bgr, valid, float(d['pitch'][fi]), vision.X_FAR, **kw)
        pred = obst > 0
        on_mat = (X > x0) & (X < x1) & (Y > y0) & (Y < y1)
        gt = box_mask(boxes, X, Y) & (valid > 0) & (xr >= 0.31) & (xr <= 1.2)
        near_box = box_mask(boxes, X, Y, 0.35)
        if any(math.hypot(b['pose'][0] - px, b['pose'][1] - py) < 0.25 for b in boxes):
            continue
        dist_box = min((math.hypot(b['pose'][0] - px, b['pose'][1] - py) for b in boxes), default=9.0)
        if gt.sum() >= 40:
            stats['box_frames'] += 1
            gd = cv2.dilate(gt.astype(np.uint8), np.ones((17, 17), np.uint8)) > 0
            if (pred & gd).any():
                stats['box_hit'] += 1
                stats['contact_err'].append(float(rng[pred & gd].min() - rng[gt].min()))
        elif dist_box > 1.5:
            stats['free_frames'] += 1
            if (pred & on_mat).sum() >= 200:
                stats['false_frames'] += 1
        inkm = lookup(ink_tol, org, X, Y) > 0
        bad = line & near_box & ~inkm
        stats['false_line_raw'] += int(bad.sum())
        stats['false_line_masked'] += int((bad & (occl == 0)).sum())
        stats['ink_near_box_lost'] += int((line & near_box & inkm & (occl > 0)).sum())
        stats['ink_near_box'] += int((line & near_box & inkm).sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--every', type=int, default=3)
    ap.add_argument('--delta-e', type=float, default=28.0)
    ap.add_argument('--open-cells', type=int, default=7)
    a = ap.parse_args()
    kw = dict(delta_e=a.delta_e, open_cells=a.open_cells)
    stats = dict(box_frames=0, box_hit=0, contact_err=[], free_frames=0, false_frames=0,
                 false_line_raw=0, false_line_masked=0, ink_near_box_lost=0, ink_near_box=0)
    for r in a.runs:
        run_one(r, a.every, kw, stats)
    e = np.array(stats['contact_err'])
    print(f"{len(a.runs)} runs, {kw}")
    print(f"box recall {stats['box_hit']}/{stats['box_frames']} = {stats['box_hit'] / max(1, stats['box_frames']):.3f}"
          + (f", contact error median {np.median(e) * 100:.1f} cm, p90 |e| {np.percentile(np.abs(e), 90) * 100:.1f} cm"
             if len(e) else ''))
    print(f"false frames {stats['false_frames']}/{stats['free_frames']} = "
          f"{stats['false_frames'] / max(1, stats['free_frames']):.3f}")
    print(f"false line cells near boxes: {stats['false_line_raw']} -> {stats['false_line_masked']} after masking; "
          f"ink cells near boxes masked {stats['ink_near_box_lost']}/{stats['ink_near_box']}")


if __name__ == '__main__':
    main()
