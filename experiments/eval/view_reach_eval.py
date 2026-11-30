#!/usr/bin/env python3
"""Which parts of the route does the camera never see before the robot gets there, for a given
view range? Pure geometry on closed-loop trajectories (logged poses), no images: a route point is
'seen' by a frame when it lies inside that frame's ground footprint (X_NEAR..x_far ahead, inside
the image's horizontal field of view, |y| <= y_half). For every route point, the first frame that
sees it gives the lead (how far ahead of the robot, along the route, it was first seen). Points the
robot reaches (within 0.31 m, the blind zone) without having seen them are 'never seen in time'.

    PYTHONPATH=src/line_follower python3 experiments/eval/view_reach_eval.py RUN [RUN ...]
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from line_follower import vision  # noqa: E402
from line_follower.perception.log import load  # noqa: E402

HALF_FOV = math.atan((vision.W / 2.0) / vision.FX)
CASES = [('1.3 m (now)', 1.3, 0.8), ('1.4 m', 1.4, 0.8), ('1.6 m', 1.6, 1.0), ('2.0 m', 2.0, 1.3)]


def route_points(route, step=0.01):
    seg = np.hypot(*np.diff(route, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    f = np.arange(0, s[-1], step)
    return np.column_stack([np.interp(f, s, route[:, 0]), np.interp(f, s, route[:, 1])]), f


def main(runs):
    tot = {c[0]: [0, 0, []] for c in CASES}
    for run in runs:
        res = json.loads((Path(run) / 'result.json').read_text())
        if not res['map'].endswith('.json'):
            continue
        meta = json.loads(Path(res['map']).read_text())
        rp, arc = route_points(np.asarray(meta['centerline'])[:, :2])
        _, d = load(Path(run) / 'perception_log')
        P = d['pose'][np.nonzero(d['used'])[0]]
        # the robot's progress along the route at each frame (nearest route point ahead of the last)
        prog = np.zeros(len(P))
        k = 0
        for j, (x, y, _) in enumerate(P):
            lo, hi = max(0, k - 30), min(len(rp), k + 60)
            k = lo + int(np.argmin(np.hypot(rp[lo:hi, 0] - x, rp[lo:hi, 1] - y)))
            prog[j] = arc[k]
        reached = arc <= prog.max() - 0.05                 # only route the robot actually drove to
        for name, xf, yh in CASES:
            first = np.full(len(rp), np.nan)
            for j, (x, y, th) in enumerate(P):
                dx, dy = rp[:, 0] - x, rp[:, 1] - y
                c, s = math.cos(th), math.sin(th)
                xr, yr = c * dx + s * dy, -s * dx + c * dy
                xc = xr - vision.CAM_X
                inside = ((xr >= vision.X_NEAR) & (xr <= xf) & (np.abs(yr) <= yh)
                          & (np.abs(yr) <= xc * math.tan(HALF_FOV)) & np.isnan(first))
                first[inside] = prog[j]
            lead = arc - first                              # how far ahead along the route at first sight
            late = reached & (np.isnan(first) | (lead < 0.31))
            t = tot[name]
            t[0] += int(late.sum())
            t[1] += int(reached.sum())
            t[2] += list(lead[reached & ~np.isnan(first)])
        print(Path(run).name, flush=True)
    print('route the robot drove to: first seen how far ahead (along the route)')
    print('| view | never seen in time (< 0.31 m ahead or never) | median lead | 10th percentile lead |')
    print('|---|---|---|---|')
    for name, _, _ in CASES:
        late, n, lead = tot[name]
        lead = np.asarray(lead)
        print(f'| {name} | {late} cm of {n} cm ({100 * late / max(1, n):.2f} %) | {np.median(lead):.2f} m | '
              f'{np.percentile(lead, 10):.2f} m |')


if __name__ == '__main__':
    main(sys.argv[1:])
