#!/usr/bin/env python3
"""Compare the IMU floor projection at descent exits on fixed Isaac validation images."""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

from descent_view_offline import DATA, REST, pose_of
from hill_phase_eval import TOL, height_at, physical_view
from perception_map_eval import ground_truth
from line_follower import terrain, vision


def phase(ramps, pose):
    for ramp in ramps:
        c, s = np.cos(ramp['heading']), np.sin(ramp['heading'])
        dx, dy = pose[:2] - (ramp['x0'], ramp['y0'])
        if abs(-s * dx + c * dy) > .18 or math.cos(pose[2] - ramp['heading']) < .82:
            continue
        station = c * dx + s * dy
        end = ramp['up'] + ramp['deck'] + ramp['down']
        if end - .06 <= station <= end + .05:
            return 'exit'
        if ramp['up'] + ramp['deck'] + .03 <= station < end - .06:
            return 'descent'
    return None


def counts(gray, pose, pitch, height, ink, visible, cutoff):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    cb, sb = math.cos(pitch), math.sin(pitch)
    ground = lambda x: np.maximum(0.0, (-height - x * sb) / cb)
    line, valid = terrain.line_mask_profile(gray, REST, ground, cutoff)
    ii, jj = np.nonzero((line > 0) & (valid > 0))
    # LineMap writes the integer-row BEV coordinates, as in descent_view_offline.
    x, y = vision.X_FAR - ii * vision.RES, vision.Y_HALF - jj * vision.RES
    xy = (np.column_stack((c*x - s*y, s*x + c*y)) + pose[:2])
    good = ink.query(xy)[0] <= TOL
    total = cKDTree(xy[good]).query(visible)[0] <= TOL
    extra = (x > .36 + 1e-8) & (x <= .50 + 1e-8)
    return [len(xy), int(good.sum()), len(visible), int(total.sum()),
            int(extra.sum()), int((good & extra).sum())]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, default=DATA / 'val')
    p.add_argument('--maps', type=Path, required=True)
    a = p.parse_args()
    cv2.setNumThreads(1)
    totals = defaultdict(lambda: np.zeros(6, dtype=int))
    frames = defaultdict(int)
    maps = defaultdict(set)
    for run in sorted(a.data.iterdir()):
        source = a.maps / (run.name + '.json')
        if not source.is_file():
            continue
        data = json.loads(source.read_text())
        ramps = data.get('ramps') or []
        if not ramps:
            continue
        _, truth, _ = ground_truth(data)
        z = height_at(ramps, truth) + data.get('line_lift_m', .001)
        mintree = cKDTree(truth)
        for frame in sorted(run.glob('*.npz')):
            with np.load(frame) as raw:
                x, y, yaw, pitch, h = pose_of(raw['world_from_usd_camera'])
                pose = np.array((x, y, yaw))
                name = phase(ramps, pose)
                body = pitch - REST
                if name is None or (name == 'descent' and body > math.radians(-3)):
                    continue
                gray = cv2.cvtColor(raw['rgb'], cv2.COLOR_RGB2GRAY)
            pts, forward, *_ = physical_view(ramps, pose, truth, z, pitch)
            visible = pts[forward <= .50 + 1e-8]
            frames[name] += 1
            maps[name].add(run.name)
            cutoff = .36 if body > math.radians(-3) else .50
            for mode, height, limit in (('short', h, .36), ('full', h, .50),
                                        ('biased', h - .007, .50), ('guard', h - .007, cutoff)):
                totals[name, mode] += counts(gray, pose, body, max(0., height), mintree, visible, limit)
    for name, n in frames.items():
        print(name, n, 'frames', len(maps[name]), 'maps; writes/correct, visible/hit, extra writes/correct')
        for (stage, mode), values in totals.items():
            if stage == name:
                print(mode, values.tolist())


if __name__ == '__main__':
    main()
