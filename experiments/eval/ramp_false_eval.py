"""False map line cells from ramps (seen from flat ground) and other sources, on Isaac perception logs.

Replays used frames into LineMap(V8 settings), remembers which frame last wrote each line cell, and
classifies false cells (> 2 cm from any painted ink) by the writing frame's slope state and by whether
the cell is on/near a ramp footprint. Also tests an oracle rule (flat frames do not write cells on or
within 0.15 m of a ramp footprint) by masking those BEV cells in the replay.

  python3 experiments/eval/ramp_false_eval.py [--out summary.json] [run_dir ...]
Run dirs default to experiments/results/lead/crest_tiles/C_tile_* and map10_video/tile_*.
Needs PYTHONPATH=src/line_follower:experiments/eval. Evaluation tool only (uses map ground truth).
"""
import argparse
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np

import perception_map_eval as pme
from line_follower import vision
from line_follower.line_map import C0, PATCH, RES, SIZE, LineMap

V8 = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3)
TOL = 0.02
NEAR_RAMP = 0.15
SAMPLE_EVERY = 30
NEAR_ROBOT = 1.0
RAMP_W = 0.60
CLASSES = ['flat_ramp', 'flat_else', 'climb', 'deck', 'descent', 'unknown']
ROOT = Path('experiments/results/lead')


def load_log(path):
    """log.load that skips chunks cut short at shutdown."""
    from line_follower.perception import log as L
    path = Path(path)
    meta = json.loads((path / 'meta.json').read_text())
    h, w = meta['grid']['shape']
    parts = [np.load(f) for f in sorted(path.glob('chunk_*.npz'))]
    parts = [p for p in parts if all(k in p.files for k in ('t', 'pose', 'line', 'valid', 'far'))]
    out = {k: np.concatenate([p[k] for p in parts]) for k in ('t', 'pose', 'pitch', 'travel', 'used')}
    for k, fill in L.OPTIONAL.items():
        out[k] = np.concatenate([p[k] if k in p.files else np.full(len(p['t']), fill) for p in parts])
    for k in ('line', 'valid'):
        bits = np.concatenate([p[k] for p in parts])
        out[k] = np.unpackbits(bits, axis=1)[:, :h * w].reshape(-1, h, w).astype(bool)
    return out


def ramp_polys(meta):
    polys = []
    for r in meta.get('ramps', []) or []:
        L = r['up'] + r['deck'] + r['down']
        c, s = math.cos(r['heading']), math.sin(r['heading'])
        pts = []
        half = r.get('width', RAMP_W) / 2
        for u, v in ((0, -half), (L, -half), (L, half), (0, half)):
            pts.append((r['x0'] + u * c - v * s, r['y0'] + u * s + v * c))
        polys.append(np.array(pts))
    return polys


class Geo:
    """Ground-truth rasters on a crop of the map grid (row = y, col = x, 5 mm)."""

    def __init__(self, meta):
        b = meta.get('mat_bounds', [0, 0, 3.3, 3.3])
        pad = 1.0
        self.i0 = int(round((b[1] - pad) / RES)) + C0
        self.i1 = int(round((b[3] + pad) / RES)) + C0
        self.j0 = int(round((b[0] - pad) / RES)) + C0
        self.j1 = int(round((b[2] + pad) / RES)) + C0
        h, w = self.i1 - self.i0, self.j1 - self.j0
        ink, _, _ = pme.ground_truth(meta)
        img = np.zeros((h, w), np.uint8)
        for a, b2 in ink:
            p = lambda q: (int(round(q[0] / RES)) + C0 - self.j0, int(round(q[1] / RES)) + C0 - self.i0)
            cv2.line(img, p(a), p(b2), 255, 1)
        self.ink_dist = cv2.distanceTransform(255 - img, cv2.DIST_L2, 5) * RES
        self.ink_pts = ink
        self.polys = ramp_polys(meta)
        rimg = np.zeros((h, w), np.uint8)
        for poly in self.polys:
            pp = np.array([[int(round(x / RES)) + C0 - self.j0, int(round(y / RES)) + C0 - self.i0]
                           for x, y in poly], np.int32)
            cv2.fillPoly(rimg, [pp], 255)
        self.ramp_dist = (cv2.distanceTransform(255 - rimg, cv2.DIST_L2, 5) * RES
                          if self.polys else np.full((h, w), 9.0, np.float32))

    def lookup(self, arr, ii, jj, outside):
        ii = ii - self.i0
        jj = jj - self.j0
        ok = (ii >= 0) & (jj >= 0) & (ii < arr.shape[0]) & (jj < arr.shape[1])
        out = np.full(len(ii), outside, np.float32)
        out[ok] = arr[ii[ok], jj[ok]]
        return out


def bev_world_grid():
    rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
    xr, yr = vision.bev_to_robot(cols + 0.0, rows + 0.0)
    return xr.astype(np.float64), yr.astype(np.float64)


def class_of(slope, near_ramp):
    if slope == 0:
        return 'flat_ramp' if near_ramp else 'flat_else'
    return {1: 'climb', 2: 'deck', 3: 'descent'}.get(int(slope), 'unknown')


def replay(d, geo, mask_rule=False, sample=True):
    """Replay used frames. Returns the map, the writer array and (if sample) near-robot samples."""
    lm = LineMap(**V8)
    writer = np.full((SIZE, SIZE), -1, np.int32)
    xr, yr = bev_world_grid()
    idx = np.nonzero(d['used'])[0]
    samples = []
    lost_px = 0
    for n, fi in enumerate(idx):
        line = (d['line'][fi] * 255).astype(np.uint8)
        valid = (d['valid'][fi] * 255).astype(np.uint8)
        px, py, th = d['pose'][fi]
        if mask_rule and int(d['slope'][fi]) == 0 and geo.polys:
            c, s = math.cos(th), math.sin(th)
            wx = px + xr * c - yr * s
            wy = py + xr * s + yr * c
            ii = np.rint(wy / RES).astype(int) + C0
            jj = np.rint(wx / RES).astype(int) + C0
            rd = geo.lookup(geo.ramp_dist, ii.ravel(), jj.ravel(), 9.0).reshape(ii.shape)
            m = (rd <= NEAR_RAMP) & (valid > 0)
            lost_px += int(m.sum())
            valid[m] = 0
            line[m] = 0
        old = None
        ox = int(round(px / RES)) + C0 - PATCH // 2
        oy = int(round(py / RES)) + C0 - PATCH // 2
        if 0 <= ox and 0 <= oy and ox + PATCH <= SIZE and oy + PATCH <= SIZE:
            old = lm.grid[oy:oy + PATCH, ox:ox + PATCH].copy()
        win = lm.update(line, valid, (px, py, th))
        if win is not None and old is not None:
            gx, seen, obs = lm.last[0], lm.last[3], lm.last[2]
            cur = lm.grid[oy:oy + PATCH, ox:ox + PATCH] > 0
            wr = writer[oy:oy + PATCH, ox:ox + PATCH]
            wr[(old > 0) & ~cur] = -1
            wr[cur & ((old == 0) | (obs & seen))] = fi
        if sample and n % SAMPLE_EVERY == 0:
            samples.append((fi, near_robot_false(lm, writer, d, geo, fi)))
    return lm, writer, samples, lost_px


def false_cells(lm, geo, ii, jj):
    dist = geo.lookup(geo.ink_dist, ii, jj, 9.0)
    return dist > TOL


def near_robot_false(lm, writer, d, geo, fi):
    px, py, th = d['pose'][fi]
    r = int(NEAR_ROBOT / RES)
    ci, cj = int(round(py / RES)) + C0, int(round(px / RES)) + C0
    a0, b0 = max(0, ci - r), max(0, cj - r)
    sub = lm.grid[a0:ci + r + 1, b0:cj + r + 1] > 0
    ii, jj = np.nonzero(sub)
    ii += a0
    jj += b0
    keep = (((ii - ci) * RES) ** 2 + ((jj - cj) * RES) ** 2) <= NEAR_ROBOT ** 2
    ii, jj = ii[keep], jj[keep]
    f = false_cells(lm, geo, ii, jj)
    return classify(writer, d, geo, ii[f], jj[f])


def classify(writer, d, geo, ii, jj):
    """-> list of dicts per false cell: cls, ahead, lat (writer-frame robot coords), world x,y."""
    out = []
    if len(ii) == 0:
        return out
    wf = writer[ii, jj]
    nr = geo.lookup(geo.ramp_dist, ii, jj, 9.0) <= NEAR_RAMP
    x = (jj - C0) * RES
    y = (ii - C0) * RES
    for k in range(len(ii)):
        f = wf[k]
        if f < 0:
            out.append((('unknown'), np.nan, np.nan, x[k], y[k]))
            continue
        px, py, th = d['pose'][f]
        dx, dy = x[k] - px, y[k] - py
        c, s = math.cos(th), math.sin(th)
        out.append((class_of(d['slope'][f], bool(nr[k])), dx * c + dy * s, -dx * s + dy * c, x[k], y[k]))
    return out


def true_cells(lm, geo):
    ii, jj = np.nonzero(lm.grid > 0)
    f = false_cells(lm, geo, ii, jj)
    return int((~f).sum()), int(f.sum())


def ink_recall(lm, geo):
    """Share of ink points (5 mm spacing) with a map line cell within 2 cm."""
    h, w = geo.ink_dist.shape
    sub = (lm.grid[geo.i0:geo.i1, geo.j0:geo.j1] > 0).astype(np.uint8)
    dm = cv2.distanceTransform(1 - sub, cv2.DIST_L2, 5) * RES
    pts = []
    for a, b in geo.ink_pts:
        n = max(1, int(np.linalg.norm(b - a) / RES))
        pts.append(np.linspace(a, b, n + 1))
    pts = np.unique(np.rint(np.concatenate(pts) / RES).astype(int), axis=0)
    jj = pts[:, 0] + C0 - geo.j0
    ii = pts[:, 1] + C0 - geo.i0
    ok = (ii >= 0) & (jj >= 0) & (ii < h) & (jj < w)
    hit = dm[ii[ok], jj[ok]] <= TOL
    return int(hit.sum()), int(len(pts))


def ramp_ink_recall(lm, geo):
    """Same, restricted to ink points on/near ramps."""
    sub = (lm.grid[geo.i0:geo.i1, geo.j0:geo.j1] > 0).astype(np.uint8)
    dm = cv2.distanceTransform(1 - sub, cv2.DIST_L2, 5) * RES
    pts = []
    for a, b in geo.ink_pts:
        n = max(1, int(np.linalg.norm(b - a) / RES))
        pts.append(np.linspace(a, b, n + 1))
    pts = np.unique(np.rint(np.concatenate(pts) / RES).astype(int), axis=0)
    jj = pts[:, 0] + C0 - geo.j0
    ii = pts[:, 1] + C0 - geo.i0
    ok = (ii >= 0) & (jj >= 0) & (ii < dm.shape[0]) & (jj < dm.shape[1])
    ii, jj = ii[ok], jj[ok]
    on = geo.ramp_dist[ii, jj] <= NEAR_RAMP
    return int((dm[ii[on], jj[on]] <= TOL).sum()), int(on.sum())


def orientation(cells, heading):
    xy = np.array([[c[3], c[4]] for c in cells])
    if len(xy) < 3:
        return None
    u, s, vt = np.linalg.svd(xy - xy.mean(0), full_matrices=False)
    ang = math.degrees(math.atan2(vt[0][1], vt[0][0]) - heading)
    ang = (ang + 90) % 180 - 90
    return round(ang, 1), round(float(s[0] / max(s[1], 1e-9)), 1)


def run_one(rd):
    rd = Path(rd)
    res = json.loads((rd / 'result.json').read_text())
    meta = json.loads(Path(res['map']).read_text())
    geo = Geo(meta)
    d = load_log(rd / 'perception_log')
    out = dict(run=rd.name, frames=int(d['used'].sum()), ramps=meta.get('ramps', []))
    lm, writer, samples, _ = replay(d, geo)
    ii, jj = np.nonzero(lm.grid > 0)
    f = false_cells(lm, geo, ii, jj)
    end = classify(writer, d, geo, ii[f], jj[f])
    out['end'] = {c: sum(1 for e in end if e[0] == c) for c in CLASSES}
    out['end_true'] = int((~f).sum())
    out['end_cells'] = [(e[0], e[1], e[2], e[3], e[4]) for e in end if e[0] == 'flat_ramp'][:2000]
    near = {c: 0 for c in CLASSES}
    worst = []
    for fi, cells in samples:
        for c in CLASSES:
            near[c] += sum(1 for e in cells if e[0] == c)
        fr = [e for e in cells if e[0] == 'flat_ramp']
        if fr:
            ah = np.array([e[1] for e in fr])
            la = np.array([e[2] for e in fr])
            hd = meta['ramps'][0]['heading'] if meta.get('ramps') else 0.0
            worst.append(dict(run=rd.name, t=round(float(d['t'][fi]), 1), n=len(fr), pose=[round(float(v), 2) for v in d['pose'][fi]],
                              ahead_mean=round(float(np.nanmean(ah)), 2), ahead_range=[round(float(np.nanmin(ah)), 2), round(float(np.nanmax(ah)), 2)],
                              lat_mean=round(float(np.nanmean(la)), 2), lat_range=[round(float(np.nanmin(la)), 2), round(float(np.nanmax(la)), 2)],
                              orient_vs_ramp_deg_and_elong=orientation(fr, hd),
                              centroid=[round(float(np.mean([e[3] for e in fr])), 2), round(float(np.mean([e[4] for e in fr])), 2)]))
    out['near'] = near
    out['near_samples'] = len(samples)
    out['worst'] = worst
    if meta.get('ramps'):
        hit, tot = ramp_ink_recall(lm, geo)
        out['base_ramp_ink'] = [hit, tot]
    out['base_ink'] = list(ink_recall(lm, geo))
    # oracle rule
    if meta.get('ramps'):
        lm2, w2, s2, lost = replay(d, geo, mask_rule=True)
        ii2, jj2 = np.nonzero(lm2.grid > 0)
        f2 = false_cells(lm2, geo, ii2, jj2)
        out['rule_end_false'] = int(f2.sum())
        out['rule_end_true'] = int((~f2).sum())
        out['rule_ink'] = list(ink_recall(lm2, geo))
        out['rule_ramp_ink'] = list(ramp_ink_recall(lm2, geo))
        nr = {c: 0 for c in CLASSES}
        for fi, cells in s2:
            for e in cells:
                nr[e[0]] += 1
        out['rule_near'] = nr
        out['rule_near_total'] = sum(nr.values())
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dirs', nargs='*')
    ap.add_argument('--out', default=None)
    ap.add_argument('--jobs', type=int, default=4)
    a = ap.parse_args()
    dirs = a.dirs or sorted(map(str, list((ROOT / 'crest_tiles').glob('C_tile_*')) + list((ROOT / 'map10_video').glob('tile_*'))))
    dirs = [d for d in dirs if (Path(d) / 'perception_log').exists() and (Path(d) / 'result.json').exists()]
    with Pool(a.jobs) as p:
        runs = p.map(run_one, dirs, chunksize=1)
    if a.out:
        Path(a.out).write_text(json.dumps(runs, default=float))
    report(runs)


def report(runs):
    def tab(key, title):
        tot = {c: sum(r[key][c] for r in runs) for c in CLASSES}
        n = sum(tot.values())
        print(f'\n{title}: total {n}')
        for c in CLASSES:
            print(f'  {c:10s} {tot[c]:9d}  {100 * tot[c] / max(n, 1):5.1f} %')
    print(f'{len(runs)} runs, {sum(1 for r in runs if r["ramps"])} with ramps, '
          f'{sum(r["near_samples"] for r in runs)} near-robot samples')
    tab('end', 'End-map false cells')
    tab('near', f'False cells within {NEAR_ROBOT} m of robot (summed over samples)')
    for sub, title in ((lambda r: bool(r['ramps']), 'runs WITH ramp'), (lambda r: not r['ramps'], 'runs WITHOUT ramp')):
        rr = [r for r in runs if sub(r)]
        print(f'\n[{title}: {len(rr)} runs]')
        for key in ('end', 'near'):
            tot = {c: sum(r[key][c] for r in rr) for c in CLASSES}
            print(f'  {key}: ' + ', '.join(f'{c}={v}' for c, v in tot.items()))
    worst = sorted((w for r in runs for w in r['worst']), key=lambda w: -w['n'])
    print('\nWorst near-robot flat_ramp samples (distinct runs first):')
    seen, shown = set(), 0
    for w in worst:
        if w['run'] in seen:
            continue
        seen.add(w['run'])
        print('  ', json.dumps(w))
        shown += 1
        if shown >= 5:
            break
    rr = [r for r in runs if 'rule_end_false' in r]
    if rr:
        bf = sum(r['end']['flat_ramp'] + r['end']['flat_else'] + r['end']['climb'] + r['end']['deck'] + r['end']['descent'] + r['end']['unknown'] for r in rr)
        af = sum(r['rule_end_false'] for r in rr)
        bt = sum(r['end_true'] for r in rr)
        at = sum(r['rule_end_true'] for r in rr)
        bn = sum(sum(r['near'].values()) for r in rr)
        an = sum(r['rule_near_total'] for r in rr)
        bi = [sum(r['base_ink'][0] for r in rr), sum(r['base_ink'][1] for r in rr)]
        ai = [sum(r['rule_ink'][0] for r in rr), sum(r['rule_ink'][1] for r in rr)]
        br = [sum(r['base_ramp_ink'][0] for r in rr), sum(r['base_ramp_ink'][1] for r in rr)]
        ar = [sum(r['rule_ramp_ink'][0] for r in rr), sum(r['rule_ramp_ink'][1] for r in rr)]
        print(f'\nOracle rule (flat frames do not write BEV cells on/within {NEAR_RAMP} m of ramp footprint), {len(rr)} ramp runs')
        print(f'  end false cells   {bf} -> {af}')
        print(f'  end true cells    {bt} -> {at}')
        print(f'  near-robot false  {bn} -> {an} (summed over samples)')
        print(f'  ink recall (all)  {bi[0]}/{bi[1]} = {bi[0] / bi[1]:.4f} -> {ai[0]}/{ai[1]} = {ai[0] / ai[1]:.4f}')
        print(f'  ink recall (on/near ramp) {br[0]}/{br[1]} = {br[0] / max(br[1], 1):.4f} -> {ar[0]}/{ar[1]} = {ar[0] / max(ar[1], 1):.4f}')


if __name__ == '__main__':
    main()
