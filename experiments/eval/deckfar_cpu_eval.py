#!/usr/bin/env python3
"""Score the opt-in deck far-line candidates on paired V10 binary BEV logs."""
import argparse
import hashlib
import json
import subprocess
import types
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np

import v10_hill_pathmap_eval as v10
from line_follower import vision
from line_follower.line_map import SIZE, LineMap
from line_follower.perception import log
from line_follower.perception.stage import deck_far_crossline


ARMS = {'V10': (0, False), 'cand1': (1, False), 'cand2': (0, True), 'both': (1, True)}
SLOPES = ('flat', 'climb', 'deck', 'descent', 'unknown')
SET_COUNTS = {'crest_tiles': 30, 'coverage_val': 10}
METRICS = ('true_cells', 'false_cells', 'recall_hit', 'recall_tot', 'ramp_hit', 'ramp_tot',
           'deck_hit', 'deck_tot', 'gap_frames', 'sample_frames')


class DeckWrites:
    """Count distinct raw-map cells erased after an empty-to-line deck write."""

    def __init__(self):
        self.active = np.zeros((SIZE, SIZE), bool)
        self.deck_writer = np.zeros_like(self.active)
        self.ever_deck = np.zeros_like(self.active)
        self.erased = np.zeros(self.active.shape, np.uint8)

    def update(self, grid, window, slope):
        prior = self.active[window]
        live = grid[window] > 0
        deck_writer = self.deck_writer[window]
        removed = prior & ~live
        self.erased[window][removed & deck_writer] |= 1 << slope
        deck_writer[removed] = False
        if slope == 2:
            added = live & ~prior
            deck_writer[added] = True
            self.ever_deck[window] |= added
        prior[:] = live

    def summarize(self, geo):
        def count(mask):
            ii, jj = np.nonzero(mask)
            dist = geo.lookup(geo.ink_dist, ii, jj, np.inf)
            true = int(np.count_nonzero(dist <= v10.TOL))
            return dict(true=true, false=len(ii) - true)

        out = {state: count(self.erased & (1 << i)) for i, state in enumerate(SLOPES)}
        out['any'] = count(self.erased)
        out['written'] = count(self.ever_deck)
        return out


def load_log(path):
    meta, data = log.load(path)
    grid = meta['grid']
    expected = [vision.BH, vision.BW, vision.X_FAR, vision.Y_HALF, vision.RES]
    if grid['shape'] + [grid['x_far_m'], grid['y_half_m'], grid['res_m']] != expected:
        raise ValueError(f'Log grid does not match replay geometry: {path}')
    return data


def replay(lm, data, used, poses, *, crossline=False, deck_zone=None, route=None):
    trace = DeckWrites() if route is not None else None
    ever_seen = np.zeros_like(deck_zone) if deck_zone is not None else None
    masks = {name: data[name].any(axis=(1, 2)) for name in ('far', 'add_only') if name in data}
    gaps = samples = added = 0
    for n, fi in enumerate(used):
        line = data['line'][fi].astype(np.uint8) * 255
        valid = data['valid'][fi].astype(np.uint8) * 255
        slope = int(data['slope'][fi])
        state = SLOPES[slope] if 0 <= slope <= 3 else 'flat'
        effective = deck_far_crossline(line, valid, state, crossline)
        if effective is not line:
            added += cv2.countNonZero(effective) - cv2.countNonZero(line)
        kwargs = {name if name == 'add_only' else 'far_mask':
                  data[name][fi].astype(np.uint8) * 255
                  for name, present in masks.items() if present[fi]}
        pose = tuple(poses[fi])
        rect = lm.update(effective, valid, pose, slope=state, elev=float(data['elev'][fi]), **kwargs)
        if rect is not None and trace is not None:
            i, j, h, w = rect
            window = np.s_[i:i + h, j:j + w]
            trace.update(lm.grid, window, slope if 0 <= slope <= 3 else 4)
            if deck_zone is not None:
                visible = lm.seen[window] > 0
                if state == 'deck':
                    deck_zone[window] |= visible & ~ever_seen[window]
                ever_seen[window] |= visible
        if route is not None and n % v10.SAMPLE_EVERY == 0:
            pts, tree = route
            gf, sf = v10.gap_stats(lm, pts, tree, pose[0], pose[1])
            gaps += gf
            samples += sf
    return trace, dict(gap_frames=gaps, sample_frames=samples, bev_gap_cells_added=added)


def baseline_class(ref):
    path = 'src/line_follower/line_follower/line_map.py'
    source = subprocess.check_output(['git', 'show', f'{ref}:{path}'])
    module = types.ModuleType('line_follower._baseline_line_map')
    exec(compile(source, f'{ref}:{path}', 'exec'), module.__dict__)
    return module.LineMap


def run_one(task):
    rd, maps_root, baseline_ref = task
    cv2.setNumThreads(1)

    def resolve_map(recorded):
        parts = Path(recorded).parts
        return maps_root.joinpath(*parts[parts.index('suites') + 1:])

    data, pts, tree, used, poses, geo, official, has_ramps = v10.load_run(rd, load_log, resolve_map)
    if official or not len(used):
        raise ValueError(f'Expected map JSON and usable perception frames: {rd}')
    map_opts = v10.CONDITIONS['V10_raw']
    zone = np.zeros((SIZE, SIZE), bool)
    out = dict(run=rd.name, frames=len(used), deck_frames=int((data['slope'][used] == 2).sum()),
               has_ramps=has_ramps, arms={})
    for name, (confirm, crossline) in ARMS.items():
        lm = LineMap(**map_opts, map_deck_far_confirm=confirm)
        trace, gaps = replay(lm, data, used, poses, crossline=crossline, route=(pts, tree),
                             deck_zone=zone if name == 'V10' else None)
        out['arms'][name] = dict(**v10.map_quality(lm, geo, has_ramps, zone), **gaps,
                                erased=trace.summarize(geo))
        if name == 'V10' and baseline_ref:
            before = baseline_class(baseline_ref)(**map_opts)
            replay(before, data, used, poses)
            np.testing.assert_array_equal(lm.grid, before.grid)
            out['baseline_grid_sha256'] = hashlib.sha256(lm.grid).hexdigest()
    return out


def aggregate(runs):
    summary = {}
    for arm in ARMS:
        rows = [run['arms'][arm] for run in runs]
        q = {key: sum(row[key] for row in rows) for key in (*METRICS, 'bev_gap_cells_added')}
        q['precision'] = q['true_cells'] / (q['true_cells'] + q['false_cells'])
        for label in ('recall', 'ramp', 'deck'):
            q[label + '_rate'] = q[label + '_hit'] / q[label + '_tot'] if q[label + '_tot'] else None
        q['gap_pct'] = 100 * q['gap_frames'] / q['sample_frames']
        q['erased'] = {state: {kind: sum(row['erased'][state][kind] for row in rows)
                              for kind in ('true', 'false')}
                       for state in (*SLOPES, 'any', 'written')}
        summary[arm] = q
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--logs-root', type=Path, required=True)
    parser.add_argument('--maps-root', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--jobs', type=int, choices=range(1, 5), default=4)
    parser.add_argument('--baseline-ref', help='Check final default grid against this git ref on the first log')
    args = parser.parse_args()
    summary = {}
    with Pool(args.jobs) as pool:
        for name, pattern in [('crest_tiles', 'crest_tiles/C_tile_*'),
                              ('coverage_val', 'coverage_val/wide/runs/*')]:
            paths = sorted(rd for rd in args.logs_root.glob(pattern) if (rd / 'perception_log').is_dir())
            if len(paths) != SET_COUNTS[name]:
                parser.error(f'{name}: expected {SET_COUNTS[name]} logs, found {len(paths)}')
            tasks = [(rd, args.maps_root, args.baseline_ref if name == 'crest_tiles' and i == 0 else None)
                     for i, rd in enumerate(paths)]
            runs = []
            for result in pool.imap_unordered(run_one, tasks, chunksize=1):
                runs.append(result)
                print(f'{name}: {len(runs)}/{len(paths)} {result["run"]}', flush=True)
            summary[name] = dict(arms=aggregate(runs), runs=sorted(runs, key=lambda run: run['run']))
            args.out.write_text(json.dumps(summary, indent=2) + '\n')


if __name__ == '__main__':
    main()
