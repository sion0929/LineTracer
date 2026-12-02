#!/usr/bin/env python3
"""Measure PerceptionStage CPU time on fixed video/log pairs, without Isaac or ROS."""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path
from time import thread_time_ns
from unittest.mock import patch

import cv2
import numpy as np

from hill_phase_eval import phase_at
from perception_log_tool import resolve_map
from stage_bench import ReplayNode, image_message, nearest_row, read_params
from line_follower import terrain
from line_follower.perception.log import load
from line_follower.perception.stage import PerceptionStage

PARAMS = Path(__file__).resolve().parents[1] / 'isaac/params'
MODES = {
    'v9_raw': None,
    'crest_up062': 'crest_up062',
    'deck_two_full': 'deck_prior_near050',
    'deck_shared': 'deck_prior_near050',
}


def full_pair(gray, theta, prior, legacy, x_max, *, blackhat):
    return tuple(terrain.line_mask_profile(gray, theta, p, x_max, blackhat=blackhat)
                 for p in (prior, legacy))


def pipeline(overlay):
    node = ReplayNode(PARAMS / 'v9_raw.yaml')
    if overlay is not None:
        for name, value in read_params(PARAMS / (overlay + '.yaml')).items():
            node.declare_parameter(name, value)
    return node, PerceptionStage(node)


def replay(run, samples, maps):
    _, data = load(run / 'perception_log')
    world = resolve_map(json.loads((run / 'result.json').read_text())['map']).with_suffix('.json')
    if maps is not None:
        world = maps / world.name
    ramps = json.loads(world.read_text())['ramps']
    pipelines = {name: pipeline(overlay) for name, overlay in MODES.items()}
    modes = tuple(MODES)
    shared_pair = terrain.line_mask_profile_pair
    cap = cv2.VideoCapture(str(run / 'camera.mp4'))
    try:
        fps = cap.get(cv2.CAP_PROP_FPS)
        if not cap.isOpened() or not math.isfinite(fps) or fps <= 0:
            raise ValueError(f'cannot open {run}/camera.mp4')
        i = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            t = i / fps
            row = nearest_row(data['t'], t)
            msg = image_message(frame, round(t * 1e9))
            phase = phase_at(ramps, data['pose'][row])
            # Rotate the order to distribute cache and host load effects among arms.
            first = i % len(modes)
            for mode in modes[first:] + modes[:first]:
                node, stage = pipelines[mode]
                node.set_frame(data, row, t, 1 / fps)
                pair = full_pair if mode == 'deck_two_full' else shared_pair
                with patch.object(terrain, 'line_mask_profile_pair', pair):
                    begin = thread_time_ns()
                    stage.process(msg)
                    ms = (thread_time_ns() - begin) / 1e6
                if i >= 30:
                    samples[mode]['all'].append(ms)
                    if phase is not None:
                        samples[mode][phase[0]].append(ms)
                    if node.slope_state == 'deck':
                        samples[mode]['tracker_deck'].append(ms)
            i += 1
    finally:
        cap.release()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('runs', nargs='+', type=Path)
    p.add_argument('--maps', type=Path, help='directory containing the JSON maps for the runs')
    args = p.parse_args()
    cv2.setNumThreads(1)
    print(f'OpenCV {cv2.__version__}; {cv2.getNumThreads()} thread; stage + map; interleaved thread CPU ms')
    samples = {mode: defaultdict(list) for mode in MODES}
    for run in args.runs:
        replay(run, samples, args.maps)
    for mode, timings in samples.items():
        for phase in ('all', 'up_crest', 'tracker_deck'):
            times = timings[phase]
            if times:
                p50, p95 = np.percentile(times, [50, 95])
                print(f'{mode:16s} {phase:12s} {len(times):6d} {p50:.3f} / {p95:.3f}', flush=True)


if __name__ == '__main__':
    main()
