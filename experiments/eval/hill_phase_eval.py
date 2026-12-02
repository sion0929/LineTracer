#!/usr/bin/env python3
"""Replay perception logs and score hill phases by forward range.

GT phase uses the axle's position on the JSON ramp. Visibility uses calibrated
image bounds and ray tests against the ramp surfaces, independently of the
detector's range cut. Map recall is measured after each update. Write recall
uses just the positive cells accepted by that frame. All distances are in metres.

  PYTHONPATH=src/line_follower python3 experiments/eval/hill_phase_eval.py RUN ... --out stats.json
"""
import argparse
import json
import math
from collections import Counter
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

from deck_far_eval import MAP_DEFAULTS, log_grid
from perception_log_tool import resolve_map
from perception_map_eval import ground_truth
from line_follower import line_map as lm
from line_follower import terrain, vision
from line_follower.perception.log import load
from line_follower.perception.slope import SlopeTracker, crest_corridor, crest_ground

PHASES = ('ascent', 'up_crest', 'deck', 'down_crest', 'descent', 'descent_exit')
EDGES = np.array([.31, .36, .50, .70, 1.00, 1.30, 1.60, 1.90, 2.20])
FIELDS = ('writes', 'correct', 'visible', 'valid', 'written_hit', 'map_hit')
TOL = .02
TRANSITION = .015
RAY_STEPS = np.linspace(.03, .98, 24)
CREST_BLACKHAT = dict(kernel=9, min_diff=30.0, rel=.25)
HEIGHT_GROUPS = ('3–5', '5–8', '8–11')
DECK_ERROR_FIELDS = ('edge_m', 'prior_edge_m', 'slope_deg', 'elev_m', 'progress')
NEAR_KERNEL = np.uint8(np.add.outer(np.arange(-4, 5) ** 2, np.arange(-4, 5) ** 2) <= 16)


def height_at(ramps, xy):
    xy = np.asarray(xy)
    z = np.zeros(xy.shape[:-1])
    for r in ramps:
        c, s = math.cos(r['heading']), math.sin(r['heading'])
        dx, dy = np.moveaxis(xy - (r['x0'], r['y0']), -1, 0)
        u, v = c * dx + s * dy, -s * dx + c * dy
        edge = r['up'] + r['deck']
        h = np.clip(np.minimum(u / r['up'], (edge + r['down'] - u) / r['down']), 0, 1)
        z = np.maximum(z, np.where(np.abs(v) <= r.get('width', .66) / 2, r['height_m'] * h, 0))
    return z


def phase_at(ramps, pose):
    for r in ramps:
        dx, dy = pose[:2] - (r['x0'], r['y0'])
        c, s = math.cos(r['heading']), math.sin(r['heading'])
        u, v = c * dx + s * dy, -s * dx + c * dy
        if abs(v) > .18 or math.cos(pose[2] - r['heading']) < math.cos(math.radians(35)):
            continue
        crest, edge = r['up'], r['up'] + r['deck']
        end = edge + r['down']
        if not 0 <= u <= end + TRANSITION:
            continue
        for i, boundary in ((1, crest), (3, edge), (5, end)):
            if abs(u - boundary) <= TRANSITION:
                return PHASES[i], r, u, v
        return ('ascent' if u < crest else 'deck' if u < edge else 'descent'), r, u, v
    return None


def forward_bins(x):
    """Band upper edges are inclusive, so the exact configured cutoff stays in-range."""
    x = np.round(x, 8)
    return np.where(x < EDGES[0], -1, np.searchsorted(EDGES[1:], x, side='left'))


def physical_view(ramps, pose, truth, z, pitch=None):
    """Ground-truth line centres with line of sight to the camera."""
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    heading = np.array([c, s])
    dx, dy = (truth - pose[:2]).T
    x, y = c * dx + s * dy, -s * dx + c * dy
    band = forward_bins(x)
    sel = (band >= 0) & (band < len(EDGES) - 1) & (np.abs(y) < 1.2)
    truth, z, x, y, band = (a[sel] for a in (truth, z, x, y, band))
    h = float(height_at(ramps, pose[:2]))
    if pitch is None:
        h1, h2 = height_at(ramps, pose[:2] + np.array([-.01, .01])[:, None] * heading)
        pitch = math.atan2(h2 - h1, .02)
    cp, sp = math.cos(pitch), math.sin(pitch)
    bx, bz = x * cp + (z - h) * sp, -x * sp + (z - h) * cp
    ui, vi = terrain.ground_to_image_h(bx, y, bz, 0.0)
    in_image = ((bx > vision.CAM_X) & (ui >= 0) & (ui <= vision.W - 1)
                & (vi >= 0) & (vi <= vision.H - 1))
    cam_xy = pose[:2] + heading * (vision.CAM_X * cp - vision.CAM_H * sp)
    cam_z = h + vision.CAM_X * sp + vision.CAM_H * cp
    xy = cam_xy + (truth[in_image] - cam_xy)[:, None, :] * RAY_STEPS[None, :, None]
    rz = cam_z + (z[in_image] - cam_z)[:, None] * RAY_STEPS
    clear = np.all(height_at(ramps, xy) <= rz + .001, axis=1)
    visible = np.flatnonzero(in_image)[clear]
    return truth[visible], x[visible], y[visible], band[visible], h


def world_cells(rows, cols):
    return (np.column_stack((cols, rows)) - lm.C0) * lm.RES


def near_grid(xy, dil, ox, oy):
    jj, ii = np.rint(xy / lm.RES).astype(int).T + lm.C0
    ii, jj = ii - oy, jj - ox
    result = np.zeros(len(xy), dtype=bool)
    ok = (ii >= 0) & (ii < dil.shape[0]) & (jj >= 0) & (jj < dil.shape[1])
    result[ok] = dil[ii[ok], jj[ok]] > 0
    return result


def lookahead(hit):
    """1 cm route samples, stop at the start of the first hole longer than 3 cm."""
    misses = 0
    for i, good in enumerate(hit):
        misses = 0 if good else misses + 1
        if misses > 3:
            return (i + 1 - misses) * .01
    return len(hit) * .01


def slope_pitch(ramps, pose):
    heading = np.array([math.cos(pose[2]), math.sin(pose[2])])
    h1, h2 = height_at(ramps, pose[:2] + np.array([-.01, .01])[:, None] * heading)
    return math.atan2(h2 - h1, .02)


def render_crest(ramps, pose, truth, z, pitch):
    """Optimistic synthetic camera image assuming matte ink and no shadows."""
    points, x, y, _, h = physical_view(ramps, pose, truth, z)
    cp, sp = math.cos(pitch), math.sin(pitch)
    # Render overlapping projected paint disks at the 5 mm GT samples.
    angles = np.arange(8) * math.tau / 8
    dx, dy = .01 * np.cos(angles), .01 * np.sin(angles)
    u, v = x[:, None] + dx, y[:, None] + dy
    c, s = math.cos(pose[2]), math.sin(pose[2])
    world = points[:, None, :] + np.column_stack((c * dx - s * dy, s * dx + c * dy))
    dz = height_at(ramps, world) + .001 - h
    px, py = terrain.ground_to_image_h(u * cp + dz * sp, v, -u * sp + dz * cp, 0.)
    gray = np.full((vision.H, vision.W), 219, dtype=np.uint8)
    for polygon in np.rint(np.stack((px, py), axis=-1) * 16).astype(np.int32):
        cv2.fillConvexPoly(gray, polygon, 50, lineType=cv2.LINE_AA, shift=4)
    return gray


def score_frame(line_map, pose, meta, grid, valid, truth, z, ink, route, arc, along, previous=None, pitch=None):
    pts, x, y, band, h = physical_view(meta['ramps'], pose, truth, z, pitch)
    rr = np.rint((grid['x_far_m'] - x) / lm.RES).astype(int)
    cc = np.rint((grid['y_half_m'] - y) / lm.RES).astype(int)
    inside = (rr >= 0) & (rr < valid.shape[0]) & (cc >= 0) & (cc < valid.shape[1])
    seen = np.zeros(len(pts), dtype=bool)
    seen[inside] = valid[rr[inside], cc[inside]]
    ox, oy, obs, accepted = line_map.last
    local = line_map.grid[oy:oy + obs.shape[0], ox:ox + obs.shape[1]]
    written_mask = obs & accepted & (local > 0)
    if previous is not None:
        written_mask |= (previous == 0) & (local > 0)
    i, j = np.nonzero(written_mask)
    written = world_cells(i + oy, j + ox)
    dx, dy = (written - pose[:2]).T
    c, s = math.cos(pose[2]), math.sin(pose[2])
    wb = forward_bins(c * dx + s * dy)
    use = (wb >= 0) & (wb < len(EDGES) - 1)
    correct = ink.query(written[use])[0] <= TOL
    hit = np.zeros(len(pts), dtype=bool)
    if use.any() and len(pts):
        hit = cKDTree(written[use][correct]).query(pts)[0] <= TOL
    # Crop a little wider than LineMap.PATCH so a physically visible but cut
    # observation can still be recalled from a previous write.
    j0, i0 = np.rint(pose[:2] / lm.RES).astype(int) + lm.C0
    r = math.ceil(2.55 / lm.RES)
    x0, y0 = max(0, j0 - r), max(0, i0 - r)
    sub = line_map.grid[y0:i0 + r + 1, x0:j0 + r + 1]
    dil = cv2.dilate(sub, NEAR_KERNEL)
    map_hit = near_grid(pts, dil, x0, y0)
    station = along + np.arange(1, 151) * .01
    station = station[station <= arc[-1]]
    ahead = np.column_stack([np.interp(station, arc, col) for col in route.T])
    length = lookahead(near_grid(ahead, dil, x0, y0))
    def bins(items):
        return np.bincount(items, minlength=len(EDGES) - 1)
    counts = np.stack((bins(wb[use]), bins(wb[use][correct]), bins(band), bins(band[seen]),
                       bins(band[hit]), bins(band[map_hit])), axis=1)
    return counts, length, h


def load_run(run):
    result = json.loads((run / 'result.json').read_text())
    track = resolve_map(result['map']).with_suffix('.json')
    data = json.loads(track.read_text())
    if not data.get('ramps'):
        return None
    _, truth, _ = ground_truth(data)
    route = np.asarray(data['centerline'])[:, :2]
    arc = np.asarray(data['arc_m'])
    meta, log = load(run / 'perception_log')
    if not log:
        raise ValueError(f'{run}: no data')
    poses = log['pose']
    truth_poses = poses
    if result.get('backend') == 'run_eval':
        x, y, _, _, _, yaw = data['start_pose']
        c, s = math.cos(yaw), math.sin(yaw)
        # Transform truth to odom so grid alignment and map bounds are unchanged.
        world_to_odom = np.array([[c, -s], [s, c]])
        spawn = np.array([x, y])
        truth = (truth - spawn) @ world_to_odom
        route = (route - spawn) @ world_to_odom
        origins = np.array([(r['x0'], r['y0']) for r in data['ramps']])
        origins = (origins - spawn) @ world_to_odom
        data = dict(data, ramps=[dict(r, x0=x0, y0=y0, heading=r['heading'] - yaw)
                                 for r, (x0, y0) in zip(data['ramps'], origins)])
        with np.load(run / 'telemetry.npz') as tele:
            columns = dict(zip(tele['columns'], tele['data'].T))
            t = columns['t'] + result['sim_stamp_origin']
            truth_poses = np.column_stack([
                np.interp(log['t'], t, a, left=np.nan, right=np.nan)
                for a in (columns['x'], columns['y'], np.unwrap(columns['yaw']))])
        truth_poses[:, :2] = (truth_poses[:, :2] - spawn) @ world_to_odom
        truth_poses[:, 2] -= yaw
    return result, data, truth, route, arc, meta, log, truth_poses


def run_one(job):
    run, every, crest_view, crest_fill_empty, crest_level_reset = job
    cv2.setNumThreads(1)
    inputs = load_run(run)
    if inputs is None:
        return dict(run=run.name, phases={})
    result, data, truth, route, arc, meta, log, truth_poses = inputs
    if result.get('backend') == 'run_eval' and crest_view:
        raise ValueError('synthetic crest replay expects Isaac poses')
    poses = log['pose']
    ink = cKDTree(truth)
    z = height_at(data['ramps'], truth) + data.get('line_lift_m', .001)
    grid = meta['grid']
    phases = {}
    geometric_deck = []
    crest_gates = []
    tracker = SlopeTracker(level_reset=crest_level_reset)
    floor_elev = 0.
    prev_travel = log['travel'][0]
    with log_grid(grid):
        line_map = lm.LineMap(**MAP_DEFAULTS)
        for i, pose in enumerate(poses):
            if not np.isfinite(pose).all():
                continue
            elev, pitch = log['elev'][i], log['imu_pitch'][i]
            travel = log['travel'][i]
            track_elev = max(0., elev - floor_elev) if crest_level_reset else elev
            tracker.update(travel - prev_travel, pitch, track_elev)
            if tracker.elev_reset:
                floor_elev = elev
                tracker.elev_reset = False
            prev_travel = travel
            if not log['used'][i]:
                continue
            true_pose = truth_poses[i]
            match = phase_at(data['ramps'], true_pose) if np.isfinite(true_pose).all() else None
            valid = log['valid'][i]
            line = log['line'][i].astype(np.uint8) * 255
            add, previous = None, None
            if 'add_only' in log and log['add_only'][i].any():
                add = np.uint8(log['add_only'][i]) * 255
            gate = 'tracker'
            estimate = tracker.ascent_crest(.44) if crest_view else None
            if estimate is not None:
                gate = 'edge'
            if match is not None and estimate is not None and abs(estimate[0]) <= .08:
                pitch = slope_pitch(data['ramps'], pose)
                body = pitch - math.radians(.33)
                gate = 'pitch' if body < math.radians(-1) else 'corridor'
                xcell = grid['x_far_m'] - (np.arange(line.shape[0]) + .5) * lm.RES
                ycell = grid['y_half_m'] - (np.arange(line.shape[1]) + .5) * lm.RES
                corridor = crest_corridor(line, xcell, ycell, .36)
                if corridor is not None and body >= math.radians(-1):
                    gray = render_crest(data['ramps'], pose, truth, z, pitch)
                    edge, grade = estimate
                    def ground(x):
                        return crest_ground(x, edge, grade, .44)
                    extra, valid_extra = terrain.line_mask_profile(
                        gray, math.radians(.33), ground, crest_view, body_pitch=body)
                    support = (xcell[:, None] > .36) & corridor & (valid_extra > 0)
                    new = support & ~valid
                    if crest_fill_empty:
                        new |= support & (line == 0) & (extra > 0)
                    gate = 'valid'
                    if new.any():
                        gate = 'write_input' if np.any(extra[new]) else 'no_ink'
                        add = np.uint8(new) * 255
                        line[new] = extra[new]
                        valid = valid | new
            if add is not None:
                ox, oy = np.rint(pose[:2] / lm.RES).astype(int) + lm.C0 - lm.PATCH // 2
                previous = line_map.grid[oy:oy + lm.PATCH, ox:ox + lm.PATCH].copy()
            rect = line_map.update(line, valid.astype(np.uint8) * 255, pose, add_only=add,
                                   far_mask=log['far'][i], slope=log['slope'][i], elev=elev)
            if rect is None or match is None:
                continue
            name, ramp, station, _ = match
            if i % every and name not in ('up_crest', 'down_crest', 'descent_exit'):
                continue
            actual_pitch = log['body_pitch'][i] if result.get('backend') == 'run_eval' else np.nan
            counts, length, h = score_frame(line_map, true_pose, data, grid, valid, truth, z, ink, route, arc,
                                            ramp['s0'] + station, previous,
                                            float(actual_pitch) if np.isfinite(actual_pitch) else None)
            if crest_view and name == 'up_crest':
                crest_gates.append([gate, length])
            height_bin = np.searchsorted([.05, .08], ramp['height_m'], side='right')
            summary = phases.setdefault(name, dict(counts=np.zeros_like(counts),
                                                    lookahead=[], elev=[[] for _ in HEIGHT_GROUPS]))
            summary['counts'] += counts
            summary['lookahead'].append(length)
            summary['elev'][height_bin].append(float(elev - h))
            if name == 'deck' and tracker.state == 'deck' and ramp.get('deck', 0) > 0:
                together = math.cos(true_pose[2] - ramp['heading'])
                edge = (ramp['up'] + ramp['deck'] - station) / together
                grade = math.atan2(ramp['height_m'] * together, ramp['down'])
                geometric_deck.append([tracker.deck_edge() - edge,
                                       tracker.deck_edge(ramp_len_prior=.44) - edge,
                                       math.degrees(tracker.climb_slope - grade),
                                       float(elev - h), (station - ramp['up']) / ramp['deck']])
    for values in phases.values():
        values['counts'] = values['counts'].tolist()
    return dict(run=run.name, phases=phases, deck_model_errors=geometric_deck, crest_gates=crest_gates)


def pct(n, d):
    return f'{n / d:.3f}' if d else '—'


def summarize(runs):
    print(f"{len(runs)} runs, {sum(bool(r['phases']) for r in runs)} reached a hill")
    for phase in PHASES:
        group = [r['phases'][phase] for r in runs if phase in r['phases']]
        if not group:
            continue
        counts = np.sum([g['counts'] for g in group], axis=0)
        lengths = np.concatenate([g['lookahead'] for g in group])
        print(f"\n{phase}: {len(group)} runs, {len(lengths)} frames, lookahead p10/p50 "
              f"{np.percentile(lengths, 10):.2f}/{np.median(lengths):.2f} m")
        print("band          writes   precision  GT visible  valid     write R  map R")
        for (lo, hi), (w, pass_, gt, valid, hit, saved) in zip(zip(EDGES, EDGES[1:]), counts):
            print(f'{lo:.2f}-{hi:.2f}   {w:9d} {pct(pass_, w):>11s} {gt:11d}'
                  f' {pct(valid, gt):>7s} {pct(hit, gt):>10s} {pct(saved, gt):>7s}')
        for k, label in enumerate(HEIGHT_GROUPS):
            e = np.concatenate([g['elev'][k] for g in group])
            if len(e):
                print(f'  height {label} cm N={len(e)} elev bias={100 * np.median(e):+.2f} cm'
                      f' p90 abs={100 * np.percentile(np.abs(e), 90):.2f} cm')
    errors = np.array([e for run in runs for e in run.get('deck_model_errors', [])])
    gates = [e for run in runs for e in run.get('crest_gates', [])]
    if gates:
        p10 = np.percentile([length for _, length in gates], 10)
        print(f'\nCrest gate (first rejection, otherwise input): {dict(Counter(g for g, _ in gates))}')
        print(f'Crest at or below p10 ({p10:.2f} m, ties included): '
              f'{dict(Counter(g for g, length in gates if length <= p10 + 1e-9))}')
    if len(errors):
        errors = errors[:, :-1] * [100, 100, 1, 100]
        print(f'\ndeck model errors {len(errors)} frames (edge cm / prior edge cm / slope deg / elev cm): '
              f'bias {np.median(errors, axis=0).round(2)}, p90 abs {np.percentile(np.abs(errors), 90, axis=0).round(2)}')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('runs', nargs='+', type=Path)
    p.add_argument('--every', type=int, default=4)
    p.add_argument('--jobs', type=int, default=1)
    p.add_argument('--synthetic-crest', type=float, default=0., metavar='RANGE',
                   help='counterfactual add-only view with synthetic images of the ascent crest')
    p.add_argument('--crest-fill-empty', action='store_true',
                   help='also try adding synthetic crest ink in valid cells where V9 wrote no ink')
    p.add_argument('--crest-level-reset', type=float, default=0., metavar='METRES',
                   help='in synthetic replay, reset the crest tracker after this much level travel')
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    if min(a.every, a.jobs) <= 0:
        p.error('every and jobs must be positive')
    if (a.crest_fill_empty or a.crest_level_reset) and not a.synthetic_crest:
        p.error('crest replay options require --synthetic-crest')
    if a.crest_level_reset < 0.:
        p.error('--crest-level-reset must be nonnegative')
    with Pool(a.jobs) as pool:
        runs = pool.map(run_one, [(r, a.every, a.synthetic_crest, a.crest_fill_empty, a.crest_level_reset)
                                  for r in a.runs], chunksize=1)
    summarize(runs)
    if a.out:
        a.out.write_text(json.dumps(dict(edges=EDGES.tolist(), fields=FIELDS,
                                         deck_error_fields=DECK_ERROR_FIELDS, runs=runs), indent=2) + '\n')


if __name__ == '__main__':
    main()
