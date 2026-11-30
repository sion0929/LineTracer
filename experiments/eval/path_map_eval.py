#!/usr/bin/env python3
"""Does path_map lose real line that raw_map has?  Route recall and precision of raw vs path_map.

For every Isaac run directory (perception_log/ + result.json) the final LineMap is rebuilt from the used
frames (V8 map settings), once at the end and once at half of the frames (path_map is rebuilt every frame).
On the mat window:
  route recall   share of route points (every 1 cm) with a cell within TOL (1.5 cm) of it
  precision      share of cells within TOL of the route polyline (Isaac odom = world coordinates)
reported for raw_map (LineMap.grid), path_map line (cleaned raw + bridges) and the centre line.

    PYTHONPATH=src/line_follower:experiments/eval python3 experiments/eval/path_map_eval.py RUN_DIR... \
        [--cache DIR] [--glob 'C_tile_*']
RUN_DIR is a run or a directory of runs (tile_* / C_tile_*).
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import path_map as PM  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.line_map import C0, PATCH, RES, SIZE, LineMap  # noqa: E402
from line_follower.perception import log as L  # noqa: E402

V8 = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3)
TOL = 0.015
NEAR_B = [(0.0, 0.5), (0.5, 0.8), (0.8, 1.05), (1.05, 9.0), (9.0, 10.0)]    # last = never seen as line
NEAR_NEVER = 9.0


def load_log(path):
    """perception.log.load that skips chunks cut short at shutdown (missing keys)."""
    path = Path(path)
    meta = json.loads((path / 'meta.json').read_text())
    h, w = meta['grid']['shape']
    parts = [np.load(f) for f in sorted(path.glob('chunk_*.npz'))]
    parts = [p for p in parts if all(k in p.files for k in ('t', 'pose', 'line', 'valid', 'far'))]
    out = {k: np.concatenate([p[k] for p in parts]) for k in ('t', 'pose', 'pitch', 'travel', 'used')}
    for k in ('line', 'valid'):
        bits = np.concatenate([p[k] for p in parts])
        out[k] = np.unpackbits(bits, axis=1)[:, :h * w].reshape(-1, h, w).astype(bool)
    return meta, out


def route_points(route, step=0.01):
    seg = np.hypot(*np.diff(route, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    f = np.arange(0, s[-1], step)
    return np.column_stack([np.interp(f, s, route[:, 0]), np.interp(f, s, route[:, 1])])


def window_slices(bounds):
    x0, y0, x1, y1 = bounds
    n = int(round((x1 - x0) / RES))
    r0, c0 = C0 + int(round(y0 / RES)), C0 + int(round(x0 / RES))
    return np.s_[r0:r0 + n, c0:c0 + n], (x0, y0)


def replay(run, fracs=(0.5, 1.0)):
    """-> {frac: dict(raw, seen, near)} windows of the map after that share of the used frames.
    near = nearest distance (m) any frame saw the cell as line from (NEAR_NEVER if never)."""
    run = Path(run)
    res = json.loads((run / 'result.json').read_text())
    mj = json.loads(Path(res['map']).read_text())
    bounds = mj.get('mat_bounds', [0, 0, 3.3, 3.3])
    _, d = load_log(run / 'perception_log')
    used = list(np.nonzero(d['used'])[0])
    cut = {int(round(f * len(used))): f for f in fracs}
    rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
    xr, _ = vision.bev_to_robot(cols + 0.0, rows + 0.0)
    xr = xr.astype(np.float32)
    lm = LineMap(**V8)
    near = np.full((SIZE, SIZE), NEAR_NEVER, np.float32)
    sl, _ = window_slices(bounds)
    out = {}
    for k, i in enumerate(used, 1):
        line = (d['line'][i] * 255).astype(np.uint8)
        valid = (d['valid'][i] * 255).astype(np.uint8)
        px, py, th = d['pose'][i]
        lm.update(line, valid, (px, py, th))
        ox = int(round(px / RES)) + C0 - PATCH // 2
        oy = int(round(py / RES)) + C0 - PATCH // 2
        c, s = math.cos(th), math.sin(th)
        tx, ty = px / RES + C0 - ox, py / RES + C0 - oy
        ax, ay = vision.X_FAR, vision.Y_HALF
        m = np.float32([[s, -c, (c * ax - s * ay) / RES + tx], [-c, -s, (s * ax + c * ay) / RES + ty]])
        ob = cv2.warpAffine(line, m, (PATCH, PATCH), flags=cv2.INTER_LINEAR) > 100
        se = cv2.warpAffine(valid, m, (PATCH, PATCH), flags=cv2.INTER_NEAREST) > 0
        dist = cv2.warpAffine(xr, m, (PATCH, PATCH), flags=cv2.INTER_NEAREST)
        nw = near[oy:oy + PATCH, ox:ox + PATCH]
        upd = ob & se & (dist < nw)
        nw[upd] = dist[upd]
        if k in cut:
            out[cut[k]] = dict(raw=lm.grid[sl] > 0, seen=lm.seen[sl] > 0, near=near[sl].copy())
    route = np.asarray(mj['centerline'])[:, :2]
    return out, route, bounds


def cell_xy(mask, bounds):
    ii, jj = np.nonzero(mask)
    return np.column_stack((bounds[0] + (jj + 0.5) * RES, bounds[1] + (ii + 0.5) * RES))


def score(mask, route, rp, bounds, rtree):
    """-> (route points hit, route points, cells on route, cells)."""
    xy = cell_xy(mask, bounds)
    if not len(xy):
        return 0, len(rp), 0, 0
    d_rp, _ = cKDTree(xy).query(rp)
    d_cell, _ = rtree.query(xy)
    return int((d_rp <= TOL).sum()), len(rp), int((d_cell <= TOL).sum()), len(xy)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--cache', help='directory for replayed windows (npz) so path_map variants iterate fast')
    ap.add_argument('--glob', default='*', help='pattern for run names inside a directory of runs')
    a = ap.parse_args()
    runs = []
    for d in a.dirs:
        p = Path(d)
        runs += [p] if (p / 'perception_log').exists() else sorted(q for q in p.glob(a.glob) if (q / 'perception_log').exists())
    cache = Path(a.cache) if a.cache else None
    tot, times, per_run = {}, [], []
    cnt = np.zeros(4, np.int64)
    nb = np.zeros((len(NEAR_B), 2), np.int64)
    brg = np.zeros(2, np.int64)
    for r in runs:
        cf = cache / f'{r.parent.name}_{r.name}.npz' if cache else None
        if cf is not None and cf.exists():
            z = np.load(cf, allow_pickle=True)
            snaps = z['snaps'].item()
            route, bounds = z['route'], list(z['bounds'])
        else:
            try:
                snaps, route, bounds = replay(r)
            except Exception as e:  # noqa: BLE001
                print('skip', r.name, e, file=sys.stderr)
                continue
            if cf is not None:
                cache.mkdir(parents=True, exist_ok=True)
                np.savez_compressed(cf, snaps=np.array(snaps, dtype=object), route=route, bounds=bounds)
        rp = route_points(route)
        rtree = cKDTree(rp)
        for frac, s in snaps.items():
            t0 = time.perf_counter()
            res = PM.build(s['raw'], seen=s['seen'], near=s['near'])
            times.append(time.perf_counter() - t0)
            line = res.line
            for name, m in (('raw', s['raw']), ('path_map', line), ('centre', res.centre)):
                sc = score(m, route, rp, bounds, rtree)
                t = tot.setdefault((frac, name), np.zeros(4))
                t += sc
                if name == 'raw':
                    raw_hit = sc[0]
                if name == 'path_map':
                    per_run.append((r.name, frac, raw_hit, sc[0], sc[1]))
            if frac == 1.0:
                for k, v in enumerate(np.bincount(res.state.ravel(), minlength=4)):
                    cnt[k] += int(v)
                xy = cell_xy(res.line & (res.state == PM.LINE), bounds)
                nr = res.near[res.line & (res.state == PM.LINE)]
                good = rtree.query(xy)[0] <= TOL
                for b, (n0, n1) in enumerate(NEAR_B):
                    sel = (nr >= n0) & (nr < n1)
                    nb[b] += (int((sel & good).sum()), int(sel.sum()))
                xy = cell_xy(res.bridges, bounds)
                if len(xy):
                    brg += (int((rtree.query(xy)[0] <= TOL).sum()), len(xy))
    print(f'{len(runs)} runs; tolerance {TOL * 100:.1f} cm; route points every 1 cm')
    print('| snapshot | map | route recall | precision |')
    print('|---|---|---|---|')
    for (frac, name), v in sorted(tot.items()):
        lab = 'final' if frac == 1.0 else f'mid ({frac:g} of frames)'
        print(f'| {lab} | {name} | {v[0] / v[1]:.4f} | {v[2] / max(v[3], 1):.4f} |')
    lost = [(n, f, rh - ph, tot_) for n, f, rh, ph, tot_ in per_run if ph < rh]
    n = cnt.sum()
    print(f'final cell state (share of window cells): unknown {cnt[0] / n:.3f}, seen empty {cnt[1] / n:.3f}, '
          f'line confirmed {cnt[2] / n:.4f}, line bridged {cnt[3] / n:.4f}')
    print(f'bridge cells on the route: {brg[0]}/{brg[1]} = {brg[0] / max(brg[1], 1):.3f}')
    print('confirmed line cells by nearest sighting distance (precision vs route only; decoys count as wrong):')
    for (n0, n1), (g, t) in zip(NEAR_B, nb):
        print(f'  {n0:g}-{n1:g} m: {g / max(t, 1):.3f} ({t} cells)')
    print(f'runs where path_map hits fewer route points than raw: {len(lost)} of {len(per_run)}')
    for n, f, dl, _ in sorted(lost, key=lambda x: -x[2])[:8]:
        print(f'  {n} @{f:g}: -{dl} cm')
    print(f'path_map.build time per call (window {s["raw"].shape}): mean {1000 * np.mean(times):.1f} ms, '
          f'max {1000 * np.max(times):.1f} ms')


if __name__ == '__main__':
    main()
