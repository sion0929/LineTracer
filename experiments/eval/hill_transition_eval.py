#!/usr/bin/env python3
"""Audit descent exit writes and crest path continuity in recorded Gazebo runs."""
import argparse
import json
import math
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

from deck_far_eval import MAP_DEFAULTS, log_grid
from hill_phase_eval import (
    NEAR_KERNEL, TOL, TRANSITION, height_at, load_run, lookahead, near_grid, phase_at,
    physical_view, world_cells,
)
from line_follower import line_map as lm
from line_follower.perception.slope import descent_recovering
from line_follower.perception.stage import REST_PITCH


def local_to_map(points, origin, target):
    angle = target[2] - origin[2]
    c, s = math.cos(angle), math.sin(angle)
    return (points - origin[:2]) @ np.array([[c, s], [-s, c]]) + target[:2]


def path_scores(grid, route, arc, along, truth_pose, odom_pose):
    stations = along + np.arange(1, 151) * .01
    stations = stations[stations <= arc[-1]]
    ahead = np.column_stack([np.interp(stations, arc, col) for col in route.T])
    aligned = local_to_map(ahead, truth_pose, odom_pose)
    all_points = np.concatenate((ahead, aligned))
    cell = np.rint(all_points / lm.RES).astype(int) + lm.C0
    bounds = np.clip(np.vstack((cell.min(0) - 4, cell.max(0) + 5)), 0, lm.SIZE)
    (x0, y0), (x1, y1) = bounds
    sub = cv2.dilate(grid[y0:y1, x0:x1], NEAR_KERNEL)
    fixed, relative = np.split(near_grid(all_points, sub, x0, y0), 2)
    first, second = lookahead(fixed), lookahead(relative)
    # Check forward coverage after the camera's near limit separately from continuity at the axle.
    return [first, second, lookahead(fixed[30:]), int(fixed[:30].sum()), int(fixed[30:70].sum()),
            int(relative[:30].sum()), int(relative[30:70].sum())]


def new_map_writes(line_map, previous):
    ox, oy, obs, accepted = line_map.last
    local = line_map.grid[oy:oy + obs.shape[0], ox:ox + obs.shape[1]]
    selected = obs & accepted & (local > 0)
    if previous is not None:
        selected |= (previous == 0) & (local > 0)
    i, j = np.nonzero(selected)
    return world_cells(i + oy, j + ox)


def apply(line_map, pose, line, valid, add, far, slope, elev):
    previous = None
    if add is not None:
        ox, oy = np.rint(pose[:2] / lm.RES).astype(int) + lm.C0 - lm.PATCH // 2
        previous = line_map.grid[oy:oy + lm.PATCH, ox:ox + lm.PATCH].copy()
    if line_map.update(line, np.uint8(valid) * 255, pose, add_only=add,
                       far_mask=far, slope=slope, elev=elev) is None:
        return None
    return new_map_writes(line_map, previous)


def write_counts(points, pose, ink, aligned=None):
    """Counts [write, correct] in true-body coordinates and at 2 cm against all paint."""
    dx, dy = (points - pose[:2]).T
    x = np.round(dx * math.cos(pose[2]) + dy * math.sin(pose[2]), 8)
    ok = (x >= .31) & (x <= .70)
    extra = (x > .36) & (x <= .50)
    good = ink.query(points if aligned is None else aligned)[0] <= TOL
    return [int(m.sum()) for m in (ok, ok & good, extra, extra & good)]


def recall_counts(points, grid, visible, ink):
    correct = points[ink.query(points)[0] <= TOL]
    hit = (cKDTree(correct).query(visible)[0] <= TOL).sum()
    occupied = np.rint(visible / lm.RES).astype(int) + lm.C0
    if not len(occupied):
        return [0, 0, 0]
    (x0, y0), (x1, y1) = np.clip(
        np.vstack((occupied.min(0) - 4, occupied.max(0) + 5)), 0, lm.SIZE)
    if x0 == x1 or y0 == y1:
        return [len(visible), int(hit), 0]
    close = cv2.dilate(grid[y0:y1, x0:x1], NEAR_KERNEL)
    return [len(visible), int(hit), int(near_grid(visible, close, x0, y0).sum())]


def after_descent(ramps, p):
    for r in ramps:
        angle = r['heading']
        c, s = math.cos(angle), math.sin(angle)
        dx, dy = p[:2] - (r['x0'], r['y0'])
        end = r['up'] + r['deck'] + r['down']
        if (TRANSITION < c * dx + s * dy - end <= .10
                and abs(-s * dx + c * dy) <= .18
                and math.cos(p[2] - angle) >= math.cos(math.radians(35))):
            return True
    return False


def run_one(run):
    cv2.setNumThreads(1)
    result, data, truth, route, arc, meta, log, truth_poses = load_run(run)
    profile = result['profile']
    ramps = data['ramps']
    ink = cKDTree(truth)
    z = height_at(ramps, truth) + data.get('line_lift_m', .001)
    crest, descent = [], []
    with log_grid(meta['grid']):
        xrows = meta['grid']['x_far_m'] - (np.arange(lm.vision.BH) + .5) * lm.RES
        base = lm.LineMap(**MAP_DEFAULTS)
        alternate = lm.LineMap(**MAP_DEFAULTS) if profile != 'v9_raw' else None
        for i, pose in enumerate(log['pose']):
            if not log['used'][i] or not np.isfinite(pose).all():
                continue
            p = truth_poses[i]
            phase = phase_at(ramps, p) if np.isfinite(p).all() else None
            line = np.uint8(log['line'][i]) * 255
            valid = log['valid'][i]
            add = np.uint8(log['add_only'][i]) * 255 if log['add_only'][i].any() else None
            pf, body = np.degrees([log['imu_pitch'][i], log['body_pitch'][i] - REST_PITCH])
            extra_descent = (profile == 'crest_deck_descent' and pf <= -3 and not valid[xrows > .50].any()
                             and valid[xrows > .36].any())
            guard = extra_descent and descent_recovering(
                log['body_pitch'][i] - REST_PITCH, log['imu_pitch'][i],
                log['elev'][i], math.radians(3))
            args = (log['far'][i], log['slope'][i], log['elev'][i])
            writes = apply(base, pose, line, valid, add, *args)
            alternate_writes = writes
            if alternate is not None:
                cut = np.zeros_like(valid)
                if profile == 'crest_up062' and add is not None:
                    # This profile has no far-add or other add-only capability enabled.
                    cut = add > 0
                elif guard:
                    cut = (xrows > .36)[:, None]
                alt_valid = valid & ~cut
                alt_add = None if add is None else np.where(cut, 0, add).astype(np.uint8)
                alternate_writes = apply(alternate, pose, line, alt_valid, alt_add, *args)
            if writes is None:
                continue
            name = phase[0] if phase else None
            if name == 'up_crest':
                _, ramp, station, lateral = phase
                along = ramp['s0'] + station
                row = dict(station=station, lateral=lateral, yaw=p[2],
                           odom_x=float(np.linalg.norm(p[:2] - pose[:2])),
                           cross_error=float((pose[:2] - p[:2]) @ np.array([-math.sin(p[2]), math.cos(p[2])])),
                           score=path_scores(base.grid, route, arc, along, p, pose),
                           alt=path_scores(alternate.grid, route, arc, along, p, pose)
                           if alternate is not None else None,
                           add_cells=int(np.count_nonzero((add > 0) & (line > 0))) if add is not None else 0)
                crest.append(row)
            if name is None and np.isfinite(p).all() and after_descent(ramps, p):
                name = 'after_exit'
            if (profile == 'crest_deck_descent' and
                    (name in ('descent_exit', 'after_exit') or (name == 'descent' and i % 4 == 0))):
                pts, fx, *_ = physical_view(ramps, p, truth, z, log['body_pitch'][i])
                visible = pts[fx <= .70 + 1e-8]
                descent.append(dict(
                    phase=name, body=body, imu=pf, extension=bool(extra_descent), guard=bool(guard),
                    height_error_cm=100 * (log['elev'][i] - height_at(ramps, p[:2])),
                    offset_cm=float(100 * np.linalg.norm(p[:2] - pose[:2])),
                    yaw_error_deg=math.degrees(math.remainder(p[2] - pose[2], math.tau)),
                    counts=write_counts(writes, p, ink),
                    aligned=write_counts(writes, p, ink, local_to_map(writes, pose, p)),
                    alt=write_counts(alternate_writes, p, ink),
                    recall=recall_counts(writes, base.grid, visible, ink),
                    alt_recall=recall_counts(alternate_writes, alternate.grid, visible, ink)))
    return dict(run=run.name, map=Path(result['map']).stem, profile=profile, crest=crest, descent=descent)


def pairs(a, b):
    if not a or not b:
        return []
    cost = np.full((len(a), len(b)), 1e6)
    for i, u in enumerate(a):
        for j, v in enumerate(b):
            ds = abs(u['station'] - v['station'])
            dy = abs(u['lateral'] - v['lateral'])
            da = abs(math.remainder(u['yaw'] - v['yaw'], math.tau))
            if ds <= .015 and dy <= .035 and da <= math.radians(8):
                cost[i, j] = ds / .015 + dy / .035 + da / math.radians(8)
    ii, jj = linear_sum_assignment(cost)
    return [(a[i], b[j]) for i, j in zip(ii, jj) if cost[i, j] < 1e6]


def describe_crest(rows, label):
    scores = np.array([r['score'] for r in rows])
    print(label, len(rows), 'p10/p50', np.percentile(scores[:, :3], [10, 50], axis=0).round(3).tolist(),
          'near/mid hit median (of 30/40)', np.median(scores[:, 3:], axis=0).tolist(),
          'cross abs median cm', round(100 * np.median([abs(r['cross_error']) for r in rows]), 2))
    alt = [r['alt'] for r in rows if r['alt'] is not None]
    if alt:
        print('without extension p10/p50', np.percentile(np.array(alt)[:, :3], [10, 50], axis=0).round(3).tolist(),
              'changes', int(np.count_nonzero(np.array(alt)[:, 0] != scores[:, 0])),
              'active current frames', sum(r['add_cells'] > 0 for r in rows))


def summarize(runs):
    base = {r['map']: r for r in runs if r['profile'] == 'v9_raw'}
    ext = {r['map']: r for r in runs if r['profile'] == 'crest_up062'}
    common = [k for k in sorted(base.keys() & ext.keys())
              if base[k]['crest'] and ext[k]['crest']
              and any(r['profile'] == 'crest_deck_descent' and r['map'] == k and r['crest'] for r in runs)]
    if common:
        for group, label in ((base, 'V9'), (ext, 'crest')):
            describe_crest([x for k in common for x in group[k]['crest']], label)
        matched = [p for k in common for p in pairs(base[k]['crest'], ext[k]['crest'])]
        if matched:
            for group, label in zip(zip(*matched), ('matched V9', 'matched crest')):
                describe_crest(group, label)
        for k in common:
            describe_crest(base[k]['crest'], k + ' V9')
            describe_crest(ext[k]['crest'], k + ' crest')
    combos = [r for r in runs if r['profile'] == 'crest_deck_descent']
    for phase in ('descent', 'descent_exit', 'after_exit'):
        rows = [f for r in combos for f in r['descent'] if f['phase'] == phase]
        for label, bucket in (('all', rows), ('extension', [f for f in rows if f['extension']]),
                              ('raw level', [f for f in rows if f['extension'] and f['body'] > -3]),
                              ('guard', [f for f in rows if f['guard']])):
            if bucket:
                print(phase, label, len(bucket), 'median h error [cm]', round(np.median([f['height_error_cm'] for f in bucket]),3),
                      'writes/correct [0.31–0.70, 0.36–0.50]',
                      {k: np.sum([f[k] for f in bucket], axis=0).tolist() for k in ('counts', 'aligned', 'alt')},
                      'visible/write hit/map hit [0.31–0.70]',
                      {k: np.sum([f[k] for f in bucket], axis=0).tolist() for k in ('recall', 'alt_recall')})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('runs', nargs='+', type=Path)
    p.add_argument('--jobs', type=int, default=1)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    with Pool(a.jobs) as pool:
        runs = pool.map(run_one, a.runs, chunksize=1)
    summarize(runs)
    a.out.write_text(json.dumps(runs, indent=2) + '\n')


if __name__ == '__main__':
    main()
