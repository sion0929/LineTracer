#!/usr/bin/env python3
"""Feed one recorded map and pose stream to the two historical RulePlanner revisions."""
import argparse
import json
import subprocess
import sys
from multiprocessing import Pool
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial import cKDTree

from hill_phase_eval import load_run
from hillpack_failure_eval import deck_frames, matching_frames, replay, settings, targets
from line_follower import node_core

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'planning'))
from offline_eval import Centerline, FakeNode, load_params, score_path  # noqa: E402

SOURCE = 'src/line_follower/line_follower/planning/rule.py'
ROOT = Path(__file__).resolve().parents[2]


def planner_at(ref, config):
    module = ModuleType('line_follower.planning.rule_replay_' + ref)
    code = subprocess.check_output(['git', 'show', f'{ref}:{SOURCE}'], cwd=ROOT)
    exec(compile(code, f'{ref}:{SOURCE}', 'exec'), module.__dict__)
    with patch.object(node_core, 'ParameterDescriptor', SimpleNamespace), patch.object(node_core, 'rng'):
        node = FakeNode(config)
    node.planner = module.RulePlanner(node)
    return node


def compare(job):
    cv2.setNumThreads(1)
    baseline, run, observation_ablations = job
    revs = [settings(p)['code'] for p in (baseline, run)]
    result, _, truth, route, arc, meta, log, _ = load_run(run)
    traj = np.load(run / 'trajectory.npy')
    fail, _, _ = targets(traj, result['progress_m'], result['reason'].startswith('stalled'), (0.,))
    onset = traj[fail, 0]
    config = load_params(ROOT / 'src/line_follower/config/rule.yaml')
    config.update(load_params(ROOT / 'experiments/isaac/params/v9_raw.yaml'))
    modes = {'V9_build': ('logged', revs[0]), 'hillpack_build': ('logged', revs[1])}
    reference, matches = None, {}
    if observation_ablations:
        _, _, _, _, _, _, reference, _ = load_run(baseline)
        matches = matching_frames(log, reference, deck_frames(log), deck_frames(reference))
        modes.update({m: (m, revs[1]) for m in ('without_crest', 'matched_deck', 'both')})
    nodes = {key: planner_at(ref, config) for key, (_, ref) in modes.items()}
    gt = Centerline(route, (0., 0., 0.))
    rows = {key: [] for key in modes}
    changed = dict.fromkeys(modes, 0)

    def on_frame(i, maps):
        t = log['t'][i]
        pose = tuple(log['pose'][i])
        station = float(np.interp(t, traj[:, 0], traj[:, 3]))
        for key, node in nodes.items():
            node.map, node.pose = maps[modes[key][0]], pose
            node.travel, node.pitch_f = log['travel'][i], log['imu_pitch'][i]
            node.planner.replan()
            if t >= onset - 1.:
                rows[key].append(score_path(node.path, gt, station))
        if t >= onset - 1.:
            for key, node in nodes.items():
                changed[key] += node.path != nodes['hillpack_build'].path

    last = np.searchsorted(log['t'], onset + .02, side='right') - 1
    replay(log, meta['grid'], reference, matches, {last: float(traj[fail, 3])}, route, arc,
           cKDTree(truth), observation_ablations, on_frame=on_frame)
    return dict(case=run.name, frames=len(rows['V9_build']), changed=changed, scores={
        key: dict(code=modes[key][1], wrong=sum(r['wrong'] for r in group),
                  lost=sum(r['lost'] for r in group),
                  good_median=float(np.median([r['good_len'] for r in group])))
        for key, group in rows.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lead', type=Path, required=True)
    parser.add_argument('--pairs', type=Path, required=True, help='hillpack_failure_eval JSON output')
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--observation-ablations', action='store_true')
    parser.add_argument('--cases', nargs='+', help='replay only these cases')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    pairs = json.loads(args.pairs.read_text())
    paths = [(args.lead / ('hillview_tiles' if p['case'].startswith('VK_') else 'climb_tiles') / p['pair'],
              args.lead / 'hillpack_tiles' / p['case'], args.observation_ablations)
             for p in pairs if args.cases is None or p['case'] in args.cases]
    if not paths:
        parser.error('no matching cases')
    with Pool(args.jobs) as pool:
        rows = pool.map(compare, paths, chunksize=1)
    args.out.write_text(json.dumps(rows, indent=2) + '\n')
    for row in rows:
        print(row)


if __name__ == '__main__':
    main()
