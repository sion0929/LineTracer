#!/usr/bin/env python3
"""How far ahead is the route already in the map, by hill phase?

Replays perception logs into the V10 map and, every few used frames, walks the ground-truth route
ahead of the robot in 1 cm steps until the first miss run longer than 3 cm (2 cm tolerance).
Reports the lookahead [m] per frame phase (flat far from ramps / flat near a ramp / climb / deck /
descent).  Planning needs the route ahead; on a ramp the view is cut to x_far_slope (0.36 m).
Evaluation tool only (map ground truth).

    PYTHONPATH=src/line_follower python3 experiments/eval/hill_lookahead.py [--jobs 16]
"""
import argparse
import json
import sys
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ramp_false_eval as RFE
import v10_hill_pathmap_eval as V
from line_follower.line_map import C0, RES, LineMap

COND = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_hill_elev=True)
EVERY = 5
MAXLA = 150          # cm
MISS = 3             # cm


def lookahead(dil, pts, k0):
    run = 0
    for i in range(1, MAXLA + 1):
        if k0 + i >= len(pts):
            return None
        a, b = pts[k0 + i]
        r = int(round(b / RES)) + C0
        c = int(round(a / RES)) + C0
        if dil[r, c]:
            run = 0
        else:
            run += 1
            if run > MISS:
                return (i - run) / 100.0
    return MAXLA / 100.0


def run_one(rd_str):
    cv2.setNumThreads(1)
    rd = Path(rd_str)
    res = json.loads((rd / 'result.json').read_text())
    meta = json.loads(Path(res['map']).read_text())
    geo = RFE.Geo(meta)
    route = V.resample_route(np.asarray(meta['centerline'], float)[:, :2])
    tree = cKDTree(route)
    d = RFE.load_log(rd / 'perception_log')
    lm = LineMap(**COND)
    out = defaultdict(list)
    kern = np.ones((9, 9), np.uint8)
    used = np.nonzero(d['used'])[0]
    for n, fi in enumerate(used):
        line = (d['line'][fi] * 255).astype(np.uint8)
        valid = (d['valid'][fi] * 255).astype(np.uint8)
        pose = tuple(float(v) for v in d['pose'][fi])
        sl = int(d['slope'][fi])
        lm.update(line, valid, pose, slope=sl, elev=float(d['elev'][fi]))
        if n % EVERY:
            continue
        dd, k0 = tree.query(pose[:2])
        if dd > 0.08:
            continue
        i, j = int(round(pose[1] / RES)) + C0, int(round(pose[0] / RES)) + C0
        sub = lm._layer()[i - 330:i + 331, j - 330:j + 331] > 0
        dil = np.zeros(lm.grid.shape, bool)
        dil[i - 330:i + 331, j - 330:j + 331] = cv2.dilate(sub.astype(np.uint8), kern) > 0
        la = lookahead(dil, route, k0)
        if la is None:
            continue
        if sl == 0:
            near = geo.lookup(geo.ramp_dist, np.array([i]), np.array([j]), 9.0)[0] < 0.5
            ph = 'flat_near_ramp' if near else 'flat'
        else:
            ph = {1: 'climb', 2: 'deck', 3: 'descent'}[sl]
        out[ph].append(la)
    return dict(run=rd.name, la={k: v for k, v in out.items()})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=16)
    ap.add_argument('--base', default='experiments/results/lead/crest_tiles')
    a = ap.parse_args()
    dirs = [str(p) for p in sorted(Path(a.base).glob('C_tile_*')) if (p / 'perception_log').exists()]
    with Pool(a.jobs) as pool:
        runs = pool.map(run_one, dirs)
    allv = defaultdict(list)
    for r in runs:
        for k, v in r['la'].items():
            allv[k] += v
    print(f'{"phase":16s} {"frames":>6s} {"p10":>5s} {"median":>6s} {"mean":>5s}  <0.3m  <0.5m')
    for k in ('flat', 'flat_near_ramp', 'climb', 'deck', 'descent'):
        v = np.array(allv.get(k, []))
        if not len(v):
            continue
        print(f'{k:16s} {len(v):6d} {np.percentile(v, 10):5.2f} {np.median(v):6.2f} {v.mean():5.2f}'
              f'  {np.mean(v < 0.3):.3f}  {np.mean(v < 0.5):.3f}')


if __name__ == '__main__':
    main()
