#!/usr/bin/env python3
"""Where and why are lines on ramps missing from the final map?

Replays crest_tiles perception logs (V10 map: near priority, far confirm 3, map_hill_elev) and, for
every ground-truth ink point on a ramp footprint (+0.15 m), records:
  part   : up / deck / down / side (along the ramp, or beside it)
  status : hit (final map) / erased (written, then removed) / unwritten (in view, never written)
           / unseen (never inside a frame's valid view)
  for unwritten / erased points: the phases (flat / climb / deck / descent) and the nearest robot
  distance from which they were in view.
Evaluation tool only (uses map ground truth).

    PYTHONPATH=src/line_follower python3 experiments/eval/hill_miss_diag.py [--jobs 16]
"""
import argparse
import json
import math
import sys
from collections import Counter
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import perception_map_eval as pme
import ramp_false_eval as RFE
from line_follower.line_map import C0, RES, LineMap

COND = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_hill_elev=True)
TOL_C = 4                     # 2 cm in cells
PH = {0: 'flat', 1: 'climb', 2: 'deck', 3: 'descent'}


def ramp_points(meta):
    _, pts, _ = pme.ground_truth(meta)
    out = []
    for r in meta['ramps']:
        c, s = math.cos(r['heading']), math.sin(r['heading'])
        L = r['up'] + r['deck'] + r['down']
        dx, dy = pts[:, 0] - r['x0'], pts[:, 1] - r['y0']
        u = dx * c + dy * s
        v = -dx * s + dy * c
        half = r.get('width', RFE.RAMP_W) / 2
        on = (u > -0.15) & (u < L + 0.15) & (np.abs(v) < half + 0.15)
        for k in np.nonzero(on)[0]:
            if abs(v[k]) > half or u[k] < 0 or u[k] > L:
                part = 'side'
            elif u[k] < r['up']:
                part = 'up'
            elif u[k] < r['up'] + r['deck']:
                part = 'deck'
            else:
                part = 'down'
            out.append((pts[k, 0], pts[k, 1], part))
    return out


def run_one(rd_str):
    cv2.setNumThreads(1)
    rd = Path(rd_str)
    res = json.loads((rd / 'result.json').read_text())
    meta = json.loads(Path(res['map']).read_text())
    if not meta.get('ramps'):
        return None
    rp = ramp_points(meta)
    if not rp:
        return None
    px = np.array([p[0] for p in rp]); py = np.array([p[1] for p in rp])
    parts = [p[2] for p in rp]
    ii = np.rint(py / RES).astype(int) + C0
    jj = np.rint(px / RES).astype(int) + C0
    d = RFE.load_log(rd / 'perception_log')
    xr, yr = RFE.bev_world_grid()
    n = len(rp)
    ever = np.zeros(n, bool)
    seen_ph = [set() for _ in range(n)]
    near = np.full(n, 9.0)
    lm = LineMap(**COND)
    lo_i, hi_i = ii.min() - 8, ii.max() + 9
    lo_j, hi_j = jj.min() - 8, jj.max() + 9
    k = np.ones((2 * TOL_C + 1, 2 * TOL_C + 1), np.uint8)
    for fi in np.nonzero(d['used'])[0]:
        line = (d['line'][fi] * 255).astype(np.uint8)
        valid = (d['valid'][fi] * 255).astype(np.uint8)
        x0, y0, th = (float(v) for v in d['pose'][fi])
        sl = int(d['slope'][fi])
        lm.update(line, valid, (x0, y0, th), slope=sl, elev=float(d['elev'][fi]))
        # which ramp points lie inside this frame's valid view
        c, s = math.cos(th), math.sin(th)
        dx, dy = px - x0, py - y0
        fx = dx * c + dy * s
        fy = -dx * s + dy * c
        rows = (vision.X_FAR - fx) / RES
        cols = (vision.Y_HALF - fy) / RES
        cc = np.rint(cols).astype(int); rr = np.rint(rows).astype(int)
        ok = (cc >= 0) & (rr >= 0) & (cc < valid.shape[1]) & (rr < valid.shape[0])
        inv = np.zeros(n, bool)
        inv[ok] = valid[rr[ok], cc[ok]] > 0
        for q in np.nonzero(inv)[0]:
            seen_ph[q].add(PH.get(sl, '?'))
        near[inv] = np.minimum(near[inv], np.hypot(fx[inv], fy[inv]))
        crop = cv2.dilate((lm.grid[lo_i:hi_i, lo_j:hi_j] > 0).astype(np.uint8), k)
        ever |= crop[ii - lo_i, jj - lo_j] > 0
    crop = cv2.dilate((lm.grid[lo_i:hi_i, lo_j:hi_j] > 0).astype(np.uint8), k)
    final = crop[ii - lo_i, jj - lo_j] > 0
    rows_out = []
    for q in range(n):
        st = ('hit' if final[q] else 'erased' if ever[q] else
              'unwritten' if seen_ph[q] else 'unseen')
        rows_out.append(dict(part=parts[q], status=st, phases='+'.join(sorted(seen_ph[q])),
                             near=round(float(near[q]), 2)))
    return dict(run=rd.name, points=rows_out)


from line_follower import vision  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=16)
    ap.add_argument('--base', default='experiments/results/lead/crest_tiles')
    ap.add_argument('--json-out')
    a = ap.parse_args()
    dirs = [str(p) for p in sorted(Path(a.base).glob('C_tile_*')) if (p / 'perception_log').exists()]
    with Pool(a.jobs) as pool:
        runs = [r for r in pool.map(run_one, dirs) if r]
    pts = [p for r in runs for p in r['points']]
    print(f'{len(runs)} ramp runs, {len(pts)} ramp ink points (5 mm)')
    print(f'{"part":6s} {"total":>6s} {"hit":>7s} {"erased":>7s} {"unwritten":>9s} {"unseen":>7s}')
    for part in ('up', 'deck', 'down', 'side', 'all'):
        sel = [p for p in pts if part == 'all' or p['part'] == part]
        cnt = Counter(p['status'] for p in sel)
        t = len(sel) or 1
        print(f'{part:6s} {len(sel):6d} ' + ' '.join(
            f'{cnt[s] / t:7.3f}' if s != 'unwritten' else f'{cnt[s] / t:9.3f}'
            for s in ('hit', 'erased', 'unwritten', 'unseen')))
    for st in ('erased', 'unwritten'):
        sel = [p for p in pts if p['status'] == st]
        print(f'\n{st}: {len(sel)} points; phases that saw them')
        for ph, c in Counter(p['phases'] for p in sel).most_common(8):
            print(f'  {ph:28s} {c:6d}')
        nb = Counter(min(int(p['near'] / 0.2), 7) for p in sel)
        print('  nearest view [m]: ' + ', '.join(f'{b * 0.2:.1f}-{b * 0.2 + 0.2:.1f}: {nb[b]}'
                                                for b in sorted(nb)))
    print('\nper run (miss = 1 - hit):')
    for r in runs:
        c = Counter(p['status'] for p in r['points'])
        t = len(r['points'])
        print(f'  {r["run"]:12s} {t:5d}  hit {c["hit"] / t:.3f}  erased {c["erased"]:4d}  '
              f'unwritten {c["unwritten"]:4d}  unseen {c["unseen"]:4d}')
    if a.json_out:
        Path(a.json_out).write_text(json.dumps(runs))


if __name__ == '__main__':
    main()
