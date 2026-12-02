#!/usr/bin/env python3
"""Score line cells activated during deck frames of a perception-log replay.

Distance is forward from the axle. A write is a raw LineMap cell changing from
empty to line, including reactivation after an erase. Counts are per frame
and distance band. Ground truth includes all painted lines. Recall measures
5 mm ink samples within 2 cm of those writes in the same band and frame.
The report gives recall over both the logged valid view and a fixed lateral
window (default ±1.2 m) so different view cutoffs can be compared.

The replay uses V9 raw-map defaults, per-log map settings where available, and
an optional ROS parameter overlay. The logs do not contain add-only masks,
freeze events, or updates lost between split nodes.

    PYTHONPATH=src/line_follower python3 experiments/eval/deck_far_eval.py RUN [RUN ...]
"""
import argparse
import json
import math
from contextlib import contextmanager
from inspect import signature
from multiprocessing import Pool
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
import yaml
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

from line_follower import line_map as lm
from line_follower.perception.log import load
from line_follower.perception.slope import deck_far_connected
from perception_log_tool import resolve_map
from perception_map_eval import ground_truth

EDGES = np.array([0.3, 0.7, 1.0, 1.3, 1.6, 1.9, 2.2])
BANDS = [f'{a:.1f}-{b:.1f}' for a, b in zip(EDGES, EDGES[1:])]
FIELDS = ('written', 'correct', 'target', 'visible', 'hit', 'visible_hit')
PAIR_XY_M = 0.05
PAIR_YAW_RAD = math.radians(10)
MAP_DEFAULTS = dict(map_mode='legacy', map_near_priority=True, map_near_margin=0,
                    map_far_confirm=3, map_hill_elev=False)
MAP_KEYS = {name for name in signature(lm.LineMap).parameters
            if not name.startswith('map_path') and name != 'map_planning_layer'}


def counts(band, mask):
    return np.bincount(band[mask], minlength=len(BANDS))


def distance_band(x):
    index = np.searchsorted(EDGES, np.round(x, 8), side='right') - 1
    return np.where(np.isclose(x, EDGES[-1], rtol=0, atol=1e-8), len(BANDS) - 1, index)


@contextmanager
def log_grid(grid):
    """Replay native map updates with the geometry embedded in this run."""
    if not math.isclose(grid['res_m'], lm.RES):
        raise ValueError(f"unsupported log cell size {grid['res_m']} m")
    h, w = grid['shape']
    far, half = grid['x_far_m'], grid['y_half_m']
    size = max(520, 2 * math.ceil(math.hypot(far, half) / lm.RES) + 20)
    with patch.multiple(lm.vision, X_FAR=far, Y_HALF=half, BH=h, BW=w), patch.object(lm, 'PATCH', size):
        yield


def deck_station(pose, ramps):
    """Ramp index and 10 cm progress bin within its deck."""
    for i, ramp in enumerate(ramps):
        dx, dy = pose[0] - ramp['x0'], pose[1] - ramp['y0']
        c, s = math.cos(ramp['heading']), math.sin(ramp['heading'])
        u, v = c * dx + s * dy, -s * dx + c * dy
        if ramp['up'] <= u < ramp['up'] + ramp['deck'] and abs(v) <= ramp.get('width', 0.66) / 2:
            return f'{i}:{int((u - ramp["up"]) / 0.10)}'
    return None


def score_frame(pose, cells, truth, ink_tree, valid, grid, half_width, tolerance):
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = (truth - (px, py)).T
    x, y = c * dx + s * dy, -s * dx + c * dy
    tb = distance_band(x)
    target = (np.abs(y) <= half_width) & (tb >= 0) & (tb < len(BANDS))
    rr = np.rint((grid['x_far_m'] - x) / lm.RES).astype(int)
    cc = np.rint((grid['y_half_m'] - y) / lm.RES).astype(int)
    inside = (target & (x <= grid['x_far_m']) & (rr >= 0) & (cc >= 0)
              & (rr < valid.shape[0]) & (cc < valid.shape[1]))
    visible = np.zeros(len(truth), dtype=bool)
    visible[inside] = valid[rr[inside], cc[inside]]
    hit = np.zeros(len(truth), dtype=bool)

    dx, dy = (cells - (px, py)).T
    cb = distance_band(c * dx + s * dy)
    written = (np.abs(-s * dx + c * dy) <= half_width) & (cb >= 0) & (cb < len(BANDS))
    correct = np.zeros(len(cells), dtype=bool)
    if written.any():
        dist, _ = ink_tree.query(cells[written])
        # GT sampling at 5 mm contributes at most half a sample along the line.
        correct[written] = dist <= tolerance
    for i in range(len(BANDS)):
        tp_cells = cells[correct & (cb == i)]
        query = target & (tb == i)
        if len(tp_cells) and query.any():
            d, _ = cKDTree(tp_cells).query(truth[query])
            hit[query] = d <= tolerance

    return np.stack((counts(cb, written), counts(cb, correct), counts(tb, target),
                     counts(tb, visible), counts(tb, hit), counts(tb, hit & visible)), axis=1)


def score_run(job):
    run, settings, pose_frame, half_width, tolerance = job
    cv2.setNumThreads(1)
    result = json.loads((run / 'result.json').read_text())
    world = resolve_map(result['map']).with_suffix('.json')
    track = json.loads(world.read_text())
    meta, log = load(run / 'perception_log')
    if not log:
        raise ValueError(f'{run}: empty perception log')
    _, truth, _ = ground_truth(track)
    if not len(truth):
        raise ValueError(f'{world}: no ground-truth ink')
    tree = cKDTree(truth)
    poses = log['pose']
    if pose_frame == 'odom':
        x, y, _, _, _, yaw = track['start_pose']
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy, da = poses.T
        poses = np.column_stack((x + c * dx - s * dy, y + s * dx + c * dy, yaw + da))
    grid = meta['grid']
    totals = np.zeros((len(BANDS), len(FIELDS)), dtype=np.int64)
    frames = {}
    used = np.flatnonzero(log['used'] & np.isfinite(poses).all(axis=1))
    geometric = {i: deck_station(poses[i], track.get('ramps', [])) for i in used}
    deck = {i: station for i, station in geometric.items() if station is not None and log['slope'][i] == 2}
    n_geometric = sum(station is not None for station in geometric.values())
    n_deck = 0
    last_deck = max(deck, default=-1)
    with log_grid(grid):
        params = {**MAP_DEFAULTS, **{k: v for k, v in meta.get('settings', {}).items()
                                      if k in MAP_KEYS and v is not None}, **settings}
        connected = params.pop('deck_far_connected', False)
        line_map = lm.LineMap(**params)
        xrow = grid['x_far_m'] - np.arange(grid['shape'][0]) * lm.RES
        for fi in used[used <= last_deck]:
            pose, world_pose = log['pose'][fi], poses[fi]
            phase = int(log['slope'][fi])
            station = deck.get(fi)
            valid = log['valid'][fi]
            line = log['line'][fi].astype(np.uint8) * 255
            if connected and phase == 2:
                line = deck_far_connected(line, xrow, lm.RES)
                valid = valid.copy()
                valid[xrow > 1.30 + 1e-6] &= line[xrow > 1.30 + 1e-6] > 0
            if station is not None:
                j0 = round(pose[0] / lm.RES) + lm.C0 - lm.PATCH // 2
                i0 = round(pose[1] / lm.RES) + lm.C0 - lm.PATCH // 2
                window = line_map.grid[i0:i0 + lm.PATCH, j0:j0 + lm.PATCH]
                previous = window.copy()
            changed = line_map.update(line,
                                      valid.astype(np.uint8) * 255, tuple(pose),
                                      far_mask=log['far'][fi], slope=phase, elev=log['elev'][fi])
            if station is not None and changed is not None:
                n_deck += 1
                rr, cc = np.nonzero((previous == 0) & (window > 0))
                cells = (np.column_stack((cc + j0, rr + i0)) - lm.C0) * lm.RES
                if pose_frame == 'odom':
                    cells = cells @ np.array([[c, s], [-s, c]]) + (x, y)
                frame_counts = score_frame(world_pose, cells, truth, tree, valid, grid, half_width, tolerance)
                totals += frame_counts
                frames.setdefault(station, []).append(dict(pose=world_pose.tolist(), counts=frame_counts.tolist()))
    return dict(run=run.name, map=str(world), deck_frames=n_deck,
                geometric_deck_frames=n_geometric, grid=grid, counts=totals.tolist(), stations=frames)


def rate(n, d):
    return f'{n / d:.4f}' if d else '—'


def report(total):
    print(f"{'band [m]':10s} {'writes':>8s} {'precision':>10s}"
          f" {'GT':>8s} {'visibility':>10s} {'recall':>10s} {'visible R':>10s}")
    for band, (written, correct, target, visible, hit, visible_hit) in zip(BANDS, total):
        print(f'{band:10s} {written:8d} {rate(correct, written):>10s} {target:8d}'
              f' {rate(visible, target):>10s} {rate(hit, target):>10s} {rate(visible_hit, visible):>10s}')


def compare(base, candidate):
    """Match frames one-to-one at each shared 10 cm deck station."""
    a = np.zeros((len(BANDS), len(FIELDS)), dtype=np.int64)
    b = np.zeros_like(a)
    n_stations = n_frames = 0
    for first, second in zip(base, candidate, strict=True):
        if first['map'] != second['map']:
            raise ValueError(f"paired runs use different maps: {first['run']} and {second['run']}")
        for station in first['stations'].keys() & second['stations'].keys():
            lhs, rhs = first['stations'][station], second['stations'][station]
            p, q = (np.array([f['pose'] for f in arm]) for arm in (lhs, rhs))
            delta = p[:, None] - q[None, :]
            xy = np.linalg.norm(delta[..., :2], axis=2)
            yaw = np.abs((delta[..., 2] + np.pi) % (2 * np.pi) - np.pi)
            ok = (xy <= PAIR_XY_M) & (yaw <= PAIR_YAW_RAD)
            # Give invalid assignments a cost above the sum of all feasible assignments.
            cost = np.where(ok, xy / PAIR_XY_M + yaw / PAIR_YAW_RAD, 2 * min(len(lhs), len(rhs)) + 1)
            i, j = linear_sum_assignment(cost)
            matched = ok[i, j]
            if matched.any():
                n_stations += 1
                n_frames += int(matched.sum())
                a += np.sum([lhs[k]['counts'] for k in i[matched]], axis=0)
                b += np.sum([rhs[k]['counts'] for k in j[matched]], axis=0)
    print(f'Comparison across {len(base)} run pairs, {n_stations} deck stations and {n_frames} matched frame pairs')
    print('Baseline')
    report(a)
    print('Candidate')
    report(b)
    return dict(stations=n_stations, frame_pairs=n_frames, max_xy_m=PAIR_XY_M,
                max_yaw_deg=math.degrees(PAIR_YAW_RAD), baseline=a.tolist(), candidate=b.tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    parser.add_argument('--baseline', type=Path, nargs='+',
                        help='compare with these runs in the same map and repeat order')
    parser.add_argument('--pose-frame', choices=('world', 'odom'), default='world')
    parser.add_argument('--half-width', type=float, default=1.2)
    parser.add_argument('--tolerance', type=float, default=0.02)
    parser.add_argument('--map-params', type=Path, help='ROS YAML for raw-map replay options')
    parser.add_argument('--deck-far-connected', action='store_true',
                        help='filter disconnected far deck ink for the candidate runs')
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    if min(args.half_width, args.tolerance, args.jobs) <= 0:
        parser.error('half-width, tolerance and jobs must be positive')
    settings = {}
    if args.map_params:
        overlay = yaml.safe_load(args.map_params.read_text())
        settings = {k: v for node in ('/**', 'follower_node')
                    for k, v in overlay.get(node, {}).get('ros__parameters', {}).items()
                    if k in MAP_KEYS}
    if args.baseline and len(args.baseline) != len(args.runs):
        parser.error('baseline and candidate must have the same number of runs')
    inputs = args.runs + (args.baseline or [])
    jobs = [(run, settings, args.pose_frame, args.half_width, args.tolerance) for run in inputs]
    if args.deck_far_connected:
        jobs[:len(args.runs)] = [(run, {**settings, 'deck_far_connected': True}, args.pose_frame,
                                 args.half_width, args.tolerance) for run in args.runs]
    if args.jobs == 1:
        scored = list(map(score_run, jobs))
    else:
        with Pool(args.jobs) as pool:
            scored = pool.map(score_run, jobs)
    runs, base = scored[:len(args.runs)], scored[len(args.runs):]
    total = np.sum([r['counts'] for r in runs], axis=0)
    print(f"{len(runs)} runs, {sum(r['deck_frames'] for r in runs)} scored deck frames "
          f"of {sum(r['geometric_deck_frames'] for r in runs)} used geometric deck frames")
    report(total)
    try:
        paired = compare(base, runs) if base else None
    except ValueError as e:
        parser.error(str(e))
    if args.out:
        args.out.write_text(json.dumps(dict(bands=BANDS, fields=FIELDS, totals=total.tolist(),
                                             half_width_m=args.half_width, tolerance_m=args.tolerance,
                                             map_params=settings, deck_far_connected=args.deck_far_connected,
                                             runs=runs, baseline=base,
                                             paired=paired), indent=2) + '\n')


if __name__ == '__main__':
    main()
