#!/usr/bin/env python3
"""Replay historical V9 / hillpack pairs at matched route stations and ablate logged hill observations."""
import argparse
import json
import math
import re
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

from deck_far_eval import MAP_DEFAULTS, log_grid
from hill_phase_eval import NEAR_KERNEL, TOL, load_run, lookahead, near_grid, world_cells
from line_follower import line_map as lm
from line_follower.perception.stage import REST_PITCH, tipped


def settings(run):
    lines = (run / 'lab.log').read_text().splitlines()
    raw = next(line for line in lines if '[perception_node]: settings:' in line)
    planner = next(line for line in lines if 'planning node started' in line)
    values = dict(re.findall(r'([\w.]+)=(\S*)', raw))
    values['planner'] = re.search(r'planner=([\w_]+)', planner)[1]
    return values


def matching_frames(a, b, ia, ib):
    """Match one-to-one without daily-path or planner state assumptions."""
    if not len(ia) or not len(ib):
        return {}
    x, y = a['pose'][ia], b['pose'][ib]
    distance = np.linalg.norm(x[:, None, :2] - y[None, :, :2], axis=2)
    bearing = x[:, None, 2] - y[None, :, 2]
    bearing = np.abs(np.arctan2(np.sin(bearing), np.cos(bearing)))
    pitch = np.abs(a['imu_pitch'][ia, None] - b['imu_pitch'][None, ib])
    da, dp = math.radians(5), math.radians(.75)
    cost = np.where((distance <= .025) & (bearing <= da) & (pitch <= dp),
                    distance / .025 + bearing / da + pitch / dp, 1e6)
    rows, cols = linear_sum_assignment(cost)
    return {int(ia[i]): int(ib[j]) for i, j in zip(rows, cols) if cost[i, j] < 1e6}


def deck_frames(log):
    active = log['used'] & (log['slope'] == 2)
    for i in np.flatnonzero(active & np.isfinite(log['body_pitch'])):
        if tipped(log['body_pitch'][i], REST_PITCH, log['imu_pitch'][i], 3.):
            active[i] = False
    return np.flatnonzero(active)


def targets(traj, progress, stopped, lookbacks):
    arc = np.maximum.accumulate(traj[:, 3])
    if stopped:
        # Match first arrival at the stalled pose rather than the repeated last frame.
        end = int(np.searchsorted(arc, progress - .01))
    else:
        on_line = np.flatnonzero(np.abs(traj[:, 4]) <= .08)
        end = min(int(on_line[-1] + 1) if len(on_line) else 0, len(traj) - 1)
    s = float(arc[end])
    indices = np.searchsorted(arc, np.maximum(0., s - np.asarray(lookbacks)))
    return end, traj[indices, 0], arc[indices]


def stations(route, arc, along):
    s = along + .01 * np.arange(1, 81)
    s = s[s <= arc[-1]]
    return np.column_stack([np.interp(s, arc, col) for col in route.T])


def coverage(grid, ahead, ink):
    if not len(ahead):
        return [0., 0, 0, 0, 0], np.empty((0, 2))
    cc = np.rint(ahead / lm.RES).astype(int) + lm.C0
    (x0, y0), (x1, y1) = np.clip(np.vstack((cc.min(0)-40, cc.max(0)+41)), 0, lm.SIZE)
    sub = grid[y0:y1, x0:x1]
    found = near_grid(ahead, cv2.dilate(sub, NEAR_KERNEL), x0, y0)
    ii, jj = np.nonzero(sub)
    cells = world_cells(ii + y0, jj + x0)
    in_window = cKDTree(ahead).query(cells)[0] <= .18
    cells = cells[in_window]
    return [lookahead(found), int(found.sum()), len(found), len(cells),
            int((ink.query(cells)[0] <= TOL).sum())], cells


def transplant(line, valid, current, reference, donor_line, donor_valid, grid):
    rows, cols = np.indices(line.shape, dtype=float)
    x = grid['x_far_m'] - rows * lm.RES
    y = grid['y_half_m'] - cols * lm.RES
    c, s = math.cos(current[2]), math.sin(current[2])
    dx = current[0] + c*x - s*y - reference[0]
    dy = current[1] + s*x + c*y - reference[1]
    c, s = math.cos(reference[2]), math.sin(reference[2])
    mx = np.float32((grid['y_half_m'] + s*dx - c*dy) / lm.RES)
    my = np.float32((grid['x_far_m'] - c*dx - s*dy) / lm.RES)
    near = x <= .50 + 1e-6
    line = np.where(near, cv2.remap(np.uint8(donor_line) * 255, mx, my, cv2.INTER_NEAREST), line)
    valid = np.where(near, cv2.remap(np.uint8(donor_valid), mx, my, cv2.INTER_NEAREST) > 0, valid)
    return line, valid


def nearest_time(log, ts):
    return np.array([np.argmin(np.abs(log['t'] - t)) for t in ts])


def first_divergence(ct, bt, cl, bl, last_station):
    """First 5 cm of sustained pose separation, compared at equal route stations."""
    sample = np.arange(.01, last_station, .01)
    poses = []
    for traj, log in ((ct, cl), (bt, bl)):
        s = np.maximum.accumulate(traj[:, 3])
        _, indices = np.unique(s, return_index=True)
        yaw = np.interp(traj[:, 0], log['t'], np.unwrap(log['pose'][:, 2]))
        poses.append(np.column_stack([
            np.interp(sample, s[indices], col[indices])
            for col in (traj[:, 0], traj[:, 1], yaw)]))
    delta = poses[0] - poses[1]
    separated = ((np.linalg.norm(delta[:, :2], axis=1) > .03)
                 | (np.abs(np.arctan2(np.sin(delta[:, 2]), np.cos(delta[:, 2]))) > math.radians(10)))
    if len(separated) >= 5:
        hit = np.flatnonzero(np.convolve(separated, np.ones(5, dtype=int), mode='valid') == 5)
        if len(hit):
            return float(sample[hit[0]])
    return None


def replay(log, grid, reference, deck_pairs, checkpoints, route, arc, ink, candidate, on_frame=None):
    modes = ('logged', 'without_crest', 'matched_deck', 'both') if candidate else ('logged',)
    captures = {}
    with log_grid(grid):
        maps = {m: lm.LineMap(**MAP_DEFAULTS) for m in modes}
        add_only = log.get('add_only')
        for i, pose in enumerate(log['pose']):
            if i > max(checkpoints):
                break
            if not np.isfinite(pose).all():
                continue
            if log['used'][i]:
                line = np.uint8(log['line'][i]) * 255
                valid = log['valid'][i]
                add = add_only[i] if add_only is not None else None
                add = add if add is not None and add.any() else None
                donor = deck_pairs.get(i)
                donor_view = None
                if donor is not None:
                    donor_view = transplant(line, valid, pose, reference['pose'][donor],
                                            reference['line'][donor], reference['valid'][donor], grid)
                for m, line_map in maps.items():
                    obs, seen = donor_view if donor_view is not None and m in ('matched_deck', 'both') else (line, valid)
                    active = add
                    if add is not None and m in ('without_crest', 'both'):
                        seen = seen & ~add
                        active = None
                    line_map.update(obs, np.uint8(seen) * 255, pose,
                                    None if active is None else np.uint8(active) * 255,
                                    far_mask=log['far'][i], slope=log['slope'][i], elev=log['elev'][i])
                if on_frame is not None:
                    on_frame(i, maps)
            if i in checkpoints:
                along = checkpoints[i]
                ahead = stations(route, arc, along)
                local = {m: coverage(line_map.grid, ahead, ink) for m, line_map in maps.items()}
                live = local['logged'][1]
                summaries = {}
                for m, (scores, cells) in local.items():
                    # Compare exact same map coordinates in the failure corridor.
                    overlap = len(set(map(tuple, live)) & set(map(tuple, cells)))
                    summaries[m] = [*scores, len(live)-overlap, len(cells)-overlap]
                captures[i] = summaries
    return captures


def classify_station(ramps, station):
    r = min(ramps, key=lambda item: abs(item['s0'] - station))
    start, crest = r['s0'], r['s0'] + r['up']
    edge = crest + r['deck']
    end = edge + r['down']
    for label, boundary in (('up_crest', crest), ('down_crest', edge), ('descent_exit', end)):
        if abs(station-boundary) <= .015:
            return label, round(station-boundary, 3)
    if station < start:
        return 'before', round(station-start, 3)
    if station > end:
        return 'after', round(station-end, 3)
    return ('ascent' if station < crest else 'deck' if station < edge else 'descent'), round(station-crest, 3)


def run_one(paths):
    cv2.setNumThreads(1)
    candidate, baseline = paths
    cr, data, truth, route, arc, cm, cl, _ = load_run(candidate)
    br, _, _, _, _, bm, bl, _ = load_run(baseline)
    cs, bs = settings(candidate), settings(baseline)
    ignored = ('code', 'planner', 'crest_up_view', 'deck_ramp_len_prior', 'deck_prior_near')
    common_differences = {k: [v, cs[k]] for k, v in bs.items()
                          if k in cs and k not in ignored and cs[k] != v}
    assert cr['map'] == br['map'] and not cr['complete'] and br['complete']
    for key in ('seed', 'hz', 'lights', 'texture'):
        assert cr[key] == br[key], (candidate, key)
    assert cm['grid'] == bm['grid'] and 'add_only' in cl
    ct, bt = [np.load(p / 'trajectory.npy') for p in paths]
    fail, times, progress = targets(ct, cr['progress_m'], cr['reason'].startswith('stalled'), (.40,.20,.10,0.))
    # Use the first V9 crossing of each candidate checkpoint; report pose discrepancy separately.
    baseline_idx = np.minimum(np.searchsorted(np.maximum.accumulate(bt[:, 3]), progress), len(bt)-1)
    ci, bi = nearest_time(cl, times), nearest_time(bl, bt[baseline_idx, 0])
    cd, bd = deck_frames(cl), deck_frames(bl)
    matches = matching_frames(cl, bl, cd, bd)
    ink = cKDTree(truth)
    crest = np.flatnonzero(cl['used'] & (cl['line'] & cl['add_only']).any(axis=(1,2)))
    divergence = first_divergence(ct, bt, cl, bl, float(progress[-1]))
    first = [float(np.interp(cl['t'][indices[0]], ct[:, 0], ct[:, 3])) if len(indices) else None
             for indices in (crest, cd)]
    hill = {}
    for label, ids in (('crest_last', crest), ('deck_last', cd)):
        if len(ids):
            i = int(ids[-1])
            hill[label] = (i, float(np.interp(cl['t'][i], ct[:, 0], ct[:, 3])))
    ac = dict(zip(ci, progress))
    ac.update(pair for pair in hill.values() if pair[0] not in ac)
    a = replay(cl, cm['grid'], bl, matches, ac, route, arc, ink, True)
    b = replay(bl, bm['grid'], None, {}, dict(zip(bi, progress)), route, arc, ink, False)
    output = []
    for i, j, s in zip(ci, bi, progress):
        pose_gap = np.linalg.norm(cl['pose'][i, :2] - bl['pose'][j, :2])
        yaw = math.degrees(abs(math.remainder(cl['pose'][i,2]-bl['pose'][j,2], math.tau)))
        output.append(dict(station=float(s), time=float(cl['t'][i]), pose_cm=float(pose_gap*100),
                           yaw_deg=yaw, V9=b[j]['logged'], hillpack=a[i],
                           crest=int((crest <= i).sum()), deck=int((cd <= i).sum()),
                           deck_pairs=int(sum(k <= i for k in matches))))
    # Deck and crest timing is estimated from recorded runtime state and the actual add-only mask.
    exposures = dict(crest=len(crest), deck=len(cd), deck_pairs=len(matches),
                     crest_before=sum(cl['t'][crest] <= ct[fail,0]), deck_before=sum(cl['t'][cd] <= ct[fail,0]))
    return dict(case=candidate.name, pair=baseline.name, reason=cr['reason'], progress=cr['progress_m'],
                onset_t=float(ct[fail,0]), onset_s=float(progress[-1]),
                failure_phase=classify_station(data['ramps'], cr['progress_m']),
                onset_phase=classify_station(data['ramps'], progress[-1]),
                code=[bs['code'], cs['code']], planner=[bs['planner'], cs['planner']],
                divergence=divergence, first_crest_deck_s=first,
                hill_checks={label: dict(station=s, maps=a[i]) for label, (i, s) in hill.items()},
                settings_differences=common_differences, exposures={k:int(v) for k,v in exposures.items()},
                checkpoints=output)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--lead', type=Path, required=True)
    p.add_argument('--jobs', type=int, default=1)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('cases', nargs='+')
    a = p.parse_args()
    paths = [(a.lead/'hillpack_tiles'/name,
              a.lead/'hillview_tiles'/('VA_'+name[3:]) if name.startswith('VK_')
              else a.lead/'climb_tiles'/('A'+name[1:])) for name in a.cases]
    with Pool(a.jobs) as pool:
        results = pool.map(run_one, paths, chunksize=1)
    a.out.write_text(json.dumps(results, indent=2)+'\n')
    for r in results:
        print(r['case'], r['failure_phase'], 'onset', round(r['onset_s'],3), r['onset_phase'],
              'divergence', r['divergence'], 'first crest/deck', r['first_crest_deck_s'],
              r['code'], r['planner'], r['settings_differences'], r['exposures'])
        for c in r['checkpoints']:
            print(round(c['station'],3), 'gap cm/deg', round(c['pose_cm'],1), round(c['yaw_deg'],1),
                  'V9', c['V9'], c['hillpack'])
        print('last hill observations', r['hill_checks'])


if __name__ == '__main__':
    main()
