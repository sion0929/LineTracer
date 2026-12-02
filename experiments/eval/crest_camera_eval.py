#!/usr/bin/env python3
"""Check the added crest rows on stored Isaac camera images.

The images are isolated, so the true edge is perturbed by +/-2 cm instead of
claiming that the runtime tracker can be recovered from individual shots.
All projection arms use the same GT-visible line samples.
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

from descent_view_offline import DATA, REST, pose_of
from hill_phase_eval import CREST_BLACKHAT, TOL, height_at, phase_at, physical_view
from perception_map_eval import ground_truth
from line_follower import terrain, vision
from line_follower.perception.slope import CREST_HALF, crest_corridor, crest_ground


def count(line, pose, ink, target, xs, ys):
    ii, jj = np.nonzero((line > 0) & (xs > .36)[:, None] & (xs <= .62)[:, None])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    xy = np.column_stack((pose[0] + c * xs[ii] - s * ys[jj], pose[1] + s * xs[ii] + c * ys[jj]))
    correct = ink.query(xy)[0] <= TOL
    return np.array([len(xy), correct.sum(), len(target),
                     (cKDTree(xy[correct]).query(target)[0] <= TOL).sum()])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--suites', type=Path, required=True)
    p.add_argument('--split', choices=('val', 'test'), required=True)
    p.add_argument('--data', type=Path, default=DATA)
    args = p.parse_args()
    cv2.setNumThreads(1)
    xs = np.round(vision.X_FAR - np.arange(vision.BH) * vision.RES, 8)
    ys = vision.Y_HALF - np.arange(vision.BW) * vision.RES
    totals = np.zeros((10, 4), dtype=int)
    frames = 0
    for folder in sorted((args.data / args.split).glob('decoy_*')):
        path = args.suites / f'decoy1000_{args.split}' / 'maps' / (folder.name + '.json')
        if not path.is_file():
            continue
        data = json.loads(path.read_text())
        ramps = data.get('ramps') or []
        if not ramps:
            continue
        _, truth, _ = ground_truth(data)
        ink = cKDTree(truth)
        z = height_at(ramps, truth) + data.get('line_lift_m', .001)
        for image in sorted(folder.glob('*.npz')):
            with np.load(image) as raw:
                px, py, yaw, pitch, _ = pose_of(raw['world_from_usd_camera'])
                pose = np.array([px, py, yaw])
                match = phase_at(ramps, pose)
                if match is None or match[0] != 'up_crest':
                    continue
                gray = cv2.cvtColor(raw['rgb'], cv2.COLOR_RGB2GRAY)
            _, ramp, u, _ = match
            world, x, *_ = physical_view(ramps, pose, truth, z)
            target = world[(x > .36) & (x <= .62)]
            frames += 1
            base, _ = terrain.line_mask_profile(gray, REST, np.zeros_like, .36)
            totals[0] += count(base, pose, ink, target, xs, ys)
            corridor = crest_corridor(base, xs - .5 * vision.RES, ys - .5 * vision.RES, .36)
            forward = math.cos(yaw - ramp['heading'])
            edge = (ramp['up'] - u) / forward
            grade = ramp['height_m'] * forward / ramp['up']
            for i, shift in enumerate((-.02, 0., .02), 1):
                def plane(x):
                    return crest_ground(x, edge + shift, grade, .44)
                line, _ = terrain.line_mask_profile(gray, REST, plane, .62, body_pitch=pitch - REST)
                totals[i] += count(line, pose, ink, target, xs, ys)
                kept, _ = terrain.line_mask_profile(gray, REST, plane, .62,
                                                    blackhat=CREST_BLACKHAT, body_pitch=pitch - REST)
                kept[:, np.abs(ys - .5 * vision.RES) > CREST_HALF] = 0
                totals[i + 3] += count(kept, pose, ink, target, xs, ys)
                anchored = np.zeros_like(line) if corridor is None else np.where(corridor, line, 0)
                totals[i + 6] += count(anchored, pose, ink, target, xs, ys)
    print(f'{args.split}: {frames} crest images, 0.36–0.62 m')
    print('condition pred correct GT hit')
    for mode, row in zip(('V9', 'edge -2cm', 'edge exact', 'edge +2cm',
                          'gated -2cm', 'gated exact', 'gated +2cm',
                          'anchored -2cm', 'anchored exact', 'anchored +2cm'), totals):
        print(mode, *row)


if __name__ == '__main__':
    main()
