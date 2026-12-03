#!/usr/bin/env python3
"""Replay Isaac perception logs (16 cores) for three line-map settings.

Conditions (all keep V8's near-priority / far-confirm):
  1. V9_raw    LineMap(near priority, far confirm 3)
  2. V10_raw   + map_hill_elev
  3. V10_path  + map_hill_elev, map_path_map, map_planning_layer='path'

For each run it reports map precision / false cells, ink recall (all and on ramps),
forward gaps over 9 cm sampled along the driven route, and per-frame update time.

  python3 experiments/eval/v10_hill_pathmap_eval.py [--jobs 16] [--sets crest_tiles ...]
                                                     [--json-out summary.json]

Evaluation tool only: it uses the map ground truth (centreline / ramps) to score.
Needs scipy and the repo root as the working directory.
"""
import argparse
import json
import math
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import perception_map_eval as pme
import ramp_false_eval as RFE
from line_follower.line_map import C0, RES, LineMap

TOL = RFE.TOL                 # 2 cm map-cell / ink tolerance
NEAR_RAMP = RFE.NEAR_RAMP     # 0.15 m ramp footprint band for ramp recall
GAP_CM = 9                    # consecutive misses (1 cm route samples) that count as a gap
SAMPLE_EVERY = 15             # used frames between gap samples
STEP = 0.01                   # route resampling [m]
LEAD = (5, 60)                # ahead window [samples] = 5 cm .. 60 cm
MIN_AHEAD = 20                # require this many ahead samples to score a gap

CONDITIONS = {
    'V9_raw': dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3),
    'V10_raw': dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3,
                    map_hill_elev=True),
    'V10_path': dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3,
                     map_hill_elev=True, map_path_map=True, map_planning_layer='path'),
}

SET_DIRS = {
    'crest_tiles': Path('experiments/results/lead/crest_tiles'),
    'coverage_val': Path('experiments/results/lead/coverage_val/wide/runs'),
    'split_v8c': Path('experiments/results/lead/split_v8c'),
}


class OfficialGeo:
    """Geo stand-in for the official track built from its centreline (no JSON meta).

    Mirrors RFE.Geo's window / ink_dist construction; ramps are not scored here.
    """

    def __init__(self, route):
        ink_pts = list(zip(route[:-1], route[1:]))
        b = [float(route[:, 0].min()) - 0.5, float(route[:, 1].min()) - 0.5,
             float(route[:, 0].max()) + 0.5, float(route[:, 1].max()) + 0.5]
        pad = 1.0
        self.i0 = int(round((b[1] - pad) / RES)) + C0
        self.i1 = int(round((b[3] + pad) / RES)) + C0
        self.j0 = int(round((b[0] - pad) / RES)) + C0
        self.j1 = int(round((b[2] + pad) / RES)) + C0
        h, w = self.i1 - self.i0, self.j1 - self.j0
        img = np.zeros((h, w), np.uint8)

        def px(q):
            return (int(round(q[0] / RES)) + C0 - self.j0,
                    int(round(q[1] / RES)) + C0 - self.i0)

        for a, b2 in ink_pts:
            cv2.line(img, px(a), px(b2), 255, 1)
        self.ink_dist = cv2.distanceTransform(255 - img, cv2.DIST_L2, 5) * RES
        self.ink_pts = ink_pts
        self.ramp_dist = np.full((h, w), 9.0, np.float32)


def resample_route(route, step=STEP):
    """Route polyline as points every `step` metres along its arc length."""
    route = np.asarray(route, float)
    if len(route) < 2:
        return route.copy()
    seg = np.linalg.norm(np.diff(route, axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(seg)]
    if arc[-1] <= 0:
        return route[:1].copy()
    s = np.arange(int(np.floor(arc[-1] / step)) + 1) * step
    return np.column_stack((np.interp(s, arc, route[:, 0]), np.interp(s, arc, route[:, 1])))


def longest_miss(hits):
    best = cur = 0
    for h in hits:
        if h:
            cur = 0
        else:
            cur += 1
            best = max(best, cur)
    return best


def gap_stats(lm, pts, tree, px, py):
    """Gap at this frame: is there a > 9 cm run of misses in the 5-60 cm ahead window?

    Returns (is_gap, scored): scored is 1 only when the ahead window is long enough.
    """
    _, k0 = tree.query((px, py))
    ahead = pts[k0 + LEAD[0]:k0 + LEAD[1]]
    if len(ahead) < MIN_AHEAD:
        return 0, 0
    hits = np.zeros(len(ahead), bool)
    for i in range(len(ahead)):
        a, b = ahead[i]
        for dx in (-0.01, 0.0, 0.01):
            for dy in (-0.01, 0.0, 0.01):
                if lm.hit(a + dx, b + dy):
                    hits[i] = True
                    break
            if hits[i]:
                break
    return (1 if longest_miss(hits) > GAP_CM else 0), 1


def map_quality(lm, geo, has_ramps, deck_zone=None):
    """Precision / false cells and ink recall (all, on-ramp) inside the geo window."""
    mask = lm._layer()[geo.i0:geo.i1, geo.j0:geo.j1] > 0
    dist = geo.ink_dist[mask]
    true_cells = int((dist <= TOL).sum())
    false_cells = int((dist > TOL).sum())
    dm = cv2.distanceTransform(1 - mask.astype(np.uint8), cv2.DIST_L2, 5) * RES
    pts = []
    for a, b in geo.ink_pts:
        n = max(1, int(np.linalg.norm(b - a) / RES))
        pts.append(np.linspace(a, b, n + 1))
    pts = np.unique(np.rint(np.concatenate(pts) / RES).astype(int), axis=0)
    h, w = dm.shape
    jj = pts[:, 0] + C0 - geo.j0
    ii = pts[:, 1] + C0 - geo.i0
    ok = (ii >= 0) & (jj >= 0) & (ii < h) & (jj < w)
    hit = dm[ii[ok], jj[ok]] <= TOL
    out = dict(true_cells=true_cells, false_cells=false_cells,
               recall_hit=int(hit.sum()), recall_tot=int(len(pts)))
    if has_ramps:
        on = geo.ramp_dist[ii[ok], jj[ok]] <= NEAR_RAMP
        out['ramp_hit'] = int((dm[ii[ok][on], jj[ok][on]] <= TOL).sum())
        out['ramp_tot'] = int(on.sum())
    else:
        out['ramp_hit'] = out['ramp_tot'] = 0
    if deck_zone is not None:
        deck = deck_zone[ii[ok] + geo.i0, jj[ok] + geo.j0]
        out.update(deck_hit=int(hit[deck].sum()), deck_tot=int(deck.sum()))
    return out


def load_run(rd, log_loader=RFE.load_log, resolve_map=Path):
    res = json.loads((rd / 'result.json').read_text())
    m = res.get('map')
    official = (not m) or m == 'official' or not str(m).endswith('.json')
    if official:
        route = np.asarray(pme.official_centerline(pme.OFFICIAL_WORLDS[0]), float)[:, :2]
        geo = OfficialGeo(route)
        has_ramps = False
    else:
        meta = json.loads(resolve_map(m).read_text())
        geo = RFE.Geo(meta)
        route = np.asarray(meta['centerline'], float)[:, :2]
        has_ramps = bool(meta.get('ramps'))
    d = log_loader(rd / 'perception_log')
    pts = resample_route(route)
    tree = cKDTree(pts)
    used = np.nonzero(d['used'])[0]
    poses = d['pose'].astype(np.float64, copy=True)
    if (not official) and len(used) and meta.get('start_pose'):
        sp = meta['start_pose']
        sx, sy = float(sp[0]), float(sp[1])
        syaw = float(sp[5]) if len(sp) >= 6 else float(sp[2])
        p0 = poses[used[0]]
        d_odom0, _ = tree.query([float(p0[0]), float(p0[1])])
        d_start, _ = tree.query([sx, sy])
        if d_start + 0.1 < d_odom0:
            c, s = math.cos(syaw), math.sin(syaw)
            x, y = poses[:, 0].copy(), poses[:, 1].copy()
            poses[:, 0] = sx + c * x - s * y
            poses[:, 1] = sy + s * x + c * y
            poses[:, 2] = poses[:, 2] + syaw
    return d, pts, tree, used, poses, geo, official, has_ramps


def run_one(rd_str):
    cv2.setNumThreads(1)
    rd = Path(rd_str)
    d, pts, tree, used, poses, geo, official, has_ramps = load_run(rd)
    out = dict(run=rd.name, official=official, has_ramps=has_ramps,
               frames=int(len(used)), conditions={})
    for name, kwargs in CONDITIONS.items():
        lm = LineMap(**kwargs)
        times = []
        gap_frames = sample_frames = 0
        for n, fi in enumerate(used):
            line = (d['line'][fi] * 255).astype(np.uint8)
            valid = (d['valid'][fi] * 255).astype(np.uint8)
            pose = tuple(float(v) for v in poses[fi])
            t0 = time.perf_counter()
            lm.update(line, valid, pose, slope=int(d['slope'][fi]),
                      elev=float(d['elev'][fi]))
            times.append((time.perf_counter() - t0) * 1000.0)
            if n % SAMPLE_EVERY == 0:
                gf, sf = gap_stats(lm, pts, tree, pose[0], pose[1])
                gap_frames += gf
                sample_frames += sf
        q = map_quality(lm, geo, has_ramps)
        q.update(gap_frames=gap_frames, sample_frames=sample_frames, times_ms=times)
        out['conditions'][name] = q
        del lm
    return out


def discover(sets_arg):
    if sets_arg:
        names = [n for n in sets_arg if n in SET_DIRS]
    else:
        names = [n for n, base in SET_DIRS.items() if base.exists()]
    groups = {}
    for name in names:
        base = SET_DIRS[name]
        if not base.exists():
            continue
        if name == 'crest_tiles':
            dirs = sorted(base.glob('C_tile_*'))
        else:
            dirs = sorted(base.iterdir())
        dirs = [d for d in dirs if (d / 'perception_log').exists()]
        if dirs:
            groups[name] = [str(d) for d in dirs]
    return groups


def aggregate(runs):
    conds = {}
    for name in CONDITIONS:
        true = sum(r['conditions'][name]['true_cells'] for r in runs)
        false = sum(r['conditions'][name]['false_cells'] for r in runs)
        rh = sum(r['conditions'][name]['recall_hit'] for r in runs)
        rt = sum(r['conditions'][name]['recall_tot'] for r in runs)
        rph = sum(r['conditions'][name]['ramp_hit'] for r in runs)
        rpt = sum(r['conditions'][name]['ramp_tot'] for r in runs)
        gf = sum(r['conditions'][name]['gap_frames'] for r in runs)
        sf = sum(r['conditions'][name]['sample_frames'] for r in runs)
        times = np.concatenate([r['conditions'][name]['times_ms'] for r in runs]) if runs else np.empty(0)
        conds[name] = dict(
            true_cells=true, false_cells=false,
            precision=(true / (true + false)) if (true + false) else None,
            recall_hit=rh, recall_tot=rt, recall=(rh / rt) if rt else None,
            ramp_hit=rph, ramp_tot=rpt, ramp_recall=(rph / rpt) if rpt else None,
            gap_frames=gf, sample_frames=sf,
            gap_pct=(100.0 * gf / sf) if sf else None,
            ms_p50=float(np.percentile(times, 50)) if len(times) else None,
            ms_p95=float(np.percentile(times, 95)) if len(times) else None,
            frames=int(sum(r['frames'] for r in runs)))
    return conds


def report(set_name, runs, conds):
    print(f'\n=== {set_name} ({len(runs)} runs, '
          f'{sum(1 for r in runs if r["has_ramps"])} with ramps) ===')
    print(f'{"condition":10s} {"precision":>10s} {"false_cells":>12s} '
          f'{"recall_all":>20s} {"recall_ramp":>20s} {"gap>9cm":>18s} '
          f'{"ms_p50":>8s} {"ms_p95":>8s}')
    for name in CONDITIONS:
        c = conds[name]
        prec = '—' if c['precision'] is None else f'{c["precision"]:.4f}'
        rec = '—' if c['recall'] is None else f'{c["recall"]:.4f} ({c["recall_hit"]}/{c["recall_tot"]})'
        ramp = ('—' if not c['ramp_tot'] or c['ramp_recall'] is None
                else f'{c["ramp_recall"]:.4f} ({c["ramp_hit"]}/{c["ramp_tot"]})')
        gap = ('—' if not c['sample_frames'] or c['gap_pct'] is None
               else f'{c["gap_frames"]}/{c["sample_frames"]} = {c["gap_pct"]:.1f}%')
        p50 = '—' if c['ms_p50'] is None else f'{c["ms_p50"]:.2f}'
        p95 = '—' if c['ms_p95'] is None else f'{c["ms_p95"]:.2f}'
        print(f'{name:10s} {prec:>10s} {c["false_cells"]:>12d} {rec:>20s} '
              f'{ramp:>20s} {gap:>18s} {p50:>8s} {p95:>8s}')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--jobs', type=int, default=16)
    ap.add_argument('--sets', nargs='+', default=None, choices=sorted(SET_DIRS),
                    help='sets to score (default: every set whose directory exists)')
    ap.add_argument('--json-out', default=None)
    a = ap.parse_args()

    groups = discover(a.sets)
    if not groups:
        ap.error('no run directories found (run from the repository root)')

    summary = {'jobs': a.jobs, 'conditions': list(CONDITIONS), 'sets': {}}
    for set_name, dirs in groups.items():
        print(f'[{set_name}] replaying {len(dirs)} runs on {a.jobs} jobs ...', flush=True)
        with Pool(a.jobs) as pool:
            runs = pool.map(run_one, dirs, chunksize=1)
        conds = aggregate(runs)
        summary['sets'][set_name] = {
            'runs': [r['run'] for r in runs],
            'frames': int(sum(r['frames'] for r in runs)),
            'conditions': conds,
        }
        report(set_name, runs, conds)

    if a.json_out:
        Path(a.json_out).write_text(json.dumps(summary, indent=2, default=float) + '\n')
        print(f'\nwrote {a.json_out}')


if __name__ == '__main__':
    main()
