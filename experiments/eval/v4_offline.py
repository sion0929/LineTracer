#!/usr/bin/env python3
"""Offline V4 (hill memory) on format-2 perception logs: union map metric per hill zone, plus
which zone / robot state wrote each wrong cell. Uses the logged slope state and pose.

    PYTHONPATH=src/line_follower python3 experiments/eval/v4_offline.py RUN_DIR [RUN_DIR ...]
RUN_DIR holds perception_log/ and job.json (experiments/planning_logs/<profile>/<run>).
"""
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'experiments/eval'))
import hill_zone_eval as H  # noqa: E402
import perception_map_eval as pme  # noqa: E402
from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.perception.log import load  # noqa: E402
from line_follower.perception.slope import HillMemory, SlopeTracker  # noqa: E402

NAMES = {0: 'flat', 1: 'climb', 2: 'deck', 3: 'descent'}


def run(run_dir, memory=True, climb_x=None, deck_x=None):
    run_dir = Path(run_dir)
    job = json.loads((run_dir / 'job.json').read_text())
    meta, ramps, _ = H.load_map(job)
    m, d = load(run_dir / 'perception_log')
    g = m['grid']
    xs = g['x_far_m'] - (np.arange(g['shape'][0]) + 0.5) * g['res_m']
    ys = g['y_half_m'] - (np.arange(g['shape'][1]) + 0.5) * g['res_m']
    bx, by = np.meshgrid(xs, ys, indexing='ij')
    lm, mem, tr = LineMap(), HillMemory(), SlopeTracker()
    first = np.full(lm.grid.shape, -1, np.int8)
    prev = d['travel'][0]
    for i in np.nonzero(d['used'])[0]:
        ds = max(0.0, d['travel'][i] - prev)
        prev = d['travel'][i]
        tr.update(ds, d['imu_pitch'][i], d['elev'][i])
        st = NAMES.get(int(d['slope'][i]), 'flat')
        mem.update(st, d['pose'][i], tr.up_len)
        line = d['line'][i].copy()
        valid = d['valid'][i].copy()
        if memory and st == 'flat':
            line[mem.mask(d['pose'][i], bx, by)] = False
        cut = climb_x if st in ('climb', 'descent') else deck_x if st == 'deck' else None
        if cut is not None:                       # shorter camera range in that state (rows beyond cut)
            line[bx > cut] = False
            valid[bx > cut] = False
        lm.update(line.astype(np.uint8) * 255, valid.astype(np.uint8) * 255, d['pose'][i])
        oy, ox, h, w = lm.last[1], lm.last[0], *lm.last[3].shape
        win = first[oy:oy + h, ox:ox + w]
        new = lm.last[3] & (lm.grid[oy:oy + h, ox:ox + w] > 60) & (win < 0)
        win[new] = int(d['slope'][i])
    r, c = np.nonzero(first >= 0)
    o = job['odom_origin']
    co, so = math.cos(o[2]), math.sin(o[2])
    x, y = (c - C0) * RES, (r - C0) * RES
    xy = np.column_stack((o[0] + co * x - so * y, o[1] + so * x + co * y))
    ink, _, _ = pme.ground_truth(meta)
    bad = pme.segment_distance(xy, ink) > meta.get('line_width_m', 0.02) / 2 + 0.01
    zones = H.classify_zones(ramps, xy)
    who = Counter((z, NAMES.get(int(s), '?')) for z, s in zip(zones[bad], first[r, c][bad]))
    return H.score_map_cells(xy, meta, ramps), who


VARIANTS = {'none': dict(memory=False), 'hill_memory': dict(memory=True)}


def main():
    runs = [a for a in sys.argv[1:] if not a.startswith('--')]
    names = [a[2:] for a in sys.argv[1:] if a.startswith('--')] or list(VARIANTS)
    for name in names:
        if name not in VARIANTS:       # e.g. climb0.33_deck0.70
            kw = dict(memory=True)
            for part in name.split('_'):
                if part.startswith('climb'):
                    kw['climb_x'] = float(part[5:])
                if part.startswith('deck'):
                    kw['deck_x'] = float(part[4:])
            VARIANTS[name] = kw
        memory = name
        scores, who = [], Counter()
        for rd in runs:
            sc, w = run(rd, **VARIANTS[name])
            scores.append(sc)
            who.update(w)
        p = H.pool_metrics(scores)
        print(name, ' '.join(
            f"{z} {p[z]['precision']:.3f}/{p[z]['recall']:.3f}" for z in ('up', 'deck', 'down', 'approach', 'flat', 'all')))
        tot = sum(who.values())
        print('   wrong cells', tot, 'by zone/state:', ', '.join(f'{k[0]}/{k[1]} {v * 100 / tot:.0f}%' for k, v in who.most_common(8)))


if __name__ == '__main__':
    main()
