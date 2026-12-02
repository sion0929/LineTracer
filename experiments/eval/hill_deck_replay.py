#!/usr/bin/env python3
"""Compare deck profiles on fixed validation images using paired V9 log errors.

Each camera pose is evaluated with three similarly progressed log samples
from the 6 cm tiles. All profiles share slope errors. The length prior changes the measured
edge error. The third arm also anchors elevation to length times grade.
The result is a projection sensitivity test, not a closed-loop replay.
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

from descent_view_offline import DATA, REST, pose_of
from hill_phase_eval import DECK_ERROR_FIELDS, EDGES, TOL, forward_bins, height_at, phase_at, physical_view
from perception_map_eval import ground_truth
from line_follower import terrain, vision
from line_follower.perception.slope import deck_near_rows


def models(errors, edge, grade, height):
    for old_edge, new_edge, slope_error, elev_error, _ in errors:
        slope = math.tan(grade + math.radians(slope_error))
        elev = max(0.0, height + elev_error)
        anchored = max(0., elev + float(np.clip(.44 * slope - elev, -.01, .01)))
        for j, (error, model_h) in enumerate(((old_edge, elev), (new_edge, elev), (new_edge, anchored))):
            def ground(x, at=edge + error, m=slope, h=model_h):
                return np.maximum(-h, -np.maximum(0.0, x - at) * m)
            yield j, ground


def compare(data, m, gray, xs, ys, samples):
    px, py, yaw, camera_pitch, _ = pose_of(m)
    pose = np.array([px, py, yaw])
    hit = phase_at(data['ramps'], pose)
    if hit is None or hit[0] != 'deck' or abs(camera_pitch) > math.radians(1.5):
        return None
    _, r, u, _ = hit
    forward = math.cos(yaw - r['heading'])
    edge = (r['up'] + r['deck'] - u) / forward
    grade = math.atan2(r['height_m'] * forward, r['down'])
    fraction = (u - r['up']) / r['deck']
    similar = samples[np.argsort(np.abs(samples[:, -1] - fraction))[:30]]
    similar = similar[np.argsort(similar[:, 0])]
    samples = similar[[len(similar) // 6, len(similar) // 2, 5 * len(similar) // 6]]

    _, truth, _ = ground_truth(data)
    ink = cKDTree(truth)
    z = height_at(data['ramps'], truth) + data.get('line_lift_m', .001)
    target, tx, ty, band, _ = physical_view(data['ramps'], pose, truth, z)
    totals = np.zeros((4, len(EDGES) - 1, 4), dtype=np.int64)
    gt = np.bincount(band, minlength=len(EDGES) - 1)
    diag = np.zeros(6, dtype=int)
    rr = np.rint((vision.X_FAR - tx) / vision.RES).astype(int)
    cc = np.rint((vision.Y_HALF - ty) / vision.RES).astype(int)
    inside = ((rr >= 0) & (rr < vision.BH) & (cc >= 0) & (cc < vision.BW))
    projected, profiles = {}, {}
    for mode, ground in models(samples, edge, grade, r['height_m']):
        profiles[mode] = ground
        projected[mode] = terrain.line_mask_profile(gray, REST, ground, vision.X_FAR)
        if mode != 2:
            continue
        near = deck_near_rows(xs, .50)[:, None]
        prior, legacy = terrain.line_mask_profile_pair(gray, REST, profiles[1], profiles[0])
        for optimized, original in ((prior, projected[1]), (legacy, projected[0])):
            for got, expected in zip(optimized, original):
                np.testing.assert_array_equal(got, expected)
        projected[3] = tuple(np.where(near, b, a) for a, b in zip(legacy, prior))
        hits = [accumulate(totals[j], line, valid, pose, xs, ys, ink, target, band, gt)
                for j, (line, valid) in projected.items()]
        lost = hits[0] & ~hits[1] & (tx > .5) & (tx <= 1.)
        still_valid = np.zeros(len(tx), dtype=bool)
        still_valid[inside] = projected[1][1][rr[inside], cc[inside]] > 0
        seam = (tx >= .475) & (tx <= .525)
        diag += [lost.sum(), (lost & still_valid).sum(), seam.sum(),
                 (hits[0] & seam).sum(), (hits[1] & seam).sum(), (hits[3] & seam).sum()]
    return totals, diag


def accumulate(total, line, valid, pose, xs, ys, ink, target, band, gt):
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    ii, jj = np.nonzero((line > 0) & (valid > 0))
    x, y = xs[ii], ys[jj]
    points = np.column_stack((px + c * x - s * y, py + s * x + c * y))
    pb = forward_bins(x)
    ok = (pb >= 0) & (pb < len(EDGES) - 1)
    correct = ok & (ink.query(points)[0] <= TOL)
    point_hit = np.zeros(len(target), dtype=bool)
    for k in range(len(gt)):
        sel = band == k
        tree = cKDTree(points[correct & (pb == k)])
        point_hit[sel] = tree.query(target[sel])[0] <= TOL
    total += np.stack((np.bincount(pb[ok], minlength=len(gt)),
                       np.bincount(pb[correct], minlength=len(gt)), gt,
                       np.bincount(band[point_hit], minlength=len(gt))), axis=1)
    return point_hit


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, default=DATA / 'val')
    p.add_argument('--maps', type=Path, required=True)
    p.add_argument('--diagnostics', type=Path, required=True)
    a = p.parse_args()
    cv2.setNumThreads(1)
    d = json.loads(a.diagnostics.read_text())
    if d['deck_error_fields'] != list(DECK_ERROR_FIELDS):
        raise ValueError('unsupported deck diagnostics fields')
    samples = np.array([v for r in d['runs'] for v in r.get('deck_model_errors', [])])
    if not len(samples):
        raise ValueError('no deck error samples')
    xs = vision.X_FAR - vision.RES * np.arange(vision.BH)
    ys = vision.Y_HALF - vision.RES * np.arange(vision.BW)
    total = np.zeros((4, len(EDGES) - 1, 4), dtype=np.int64)
    diagnostics = np.zeros(6, dtype=int)
    frames, maps = 0, set()
    for run in sorted(a.data.iterdir()):
        mp = a.maps / (run.name + '.json')
        if not mp.is_file():
            continue
        data = json.loads(mp.read_text())
        for path in sorted(run.glob('*.npz')):
            with np.load(path) as raw:
                m = raw['world_from_usd_camera']
                if (phase_at(data.get('ramps') or [], np.array(pose_of(m)[:3])) or ('-',))[0] != 'deck':
                    continue
                gray = cv2.cvtColor(raw['rgb'], cv2.COLOR_RGB2GRAY)
            sc = compare(data, m, gray, xs, ys, samples)
            if sc is not None:
                total += sc[0]
                diagnostics += sc[1]
                frames += 1
                maps.add(run.name)
    print(f'{frames} images across {len(maps)} maps, 3 paired error samples per image')
    for i, name in enumerate(('V9', 'deck length prior', 'deck length and height', 'near-only deck prior')):
        print(name)
        for (lo, hi), (n, tp, gt, hit) in zip(zip(EDGES, EDGES[1:]), total[i]):
            precision = f'{tp / n:.4f}' if n else '—'
            recall = f'{hit / gt:.4f}' if gt else '—'
            print(f'{lo:.2f}-{hi:.2f} m P={precision} R={recall} (TP/pred {tp}/{n}, hit/GT {hit}/{gt})')
    lost, valid, gt, baseline, prior, hybrid = diagnostics
    print(f'0.50–1.00 m: {lost} V9 hits lost by full prior; {valid} still passed validity')
    print(f'0.475–0.525 m seam hits / {gt} GT: V9 {baseline}, full prior {prior}, hybrid {hybrid}')


if __name__ == '__main__':
    main()
