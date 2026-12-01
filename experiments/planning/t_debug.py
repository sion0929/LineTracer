#!/usr/bin/env python3
"""Picture the map at the moment a planner accepts the finish T (or at a given frame).

  python3 experiments/planning/t_debug.py RUN_DIR [--planner rule] [--set finish_min_dist=0] [--frame N | --s ARC] --out t.png

Crop 1.2 m around the T point: grey = seen, white = line, green = GT centerline,
red = planner path, blue dot = robot, yellow ring = t_point.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import offline_eval as oe  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--planner', default='rule')
    ap.add_argument('--set', nargs='*', default=[])
    ap.add_argument('--params', default='', help='ROS params yaml (Gazebo runs: src/line_follower/config/rule.yaml)')
    ap.add_argument('--frame', type=int, default=-1)
    ap.add_argument('--s', type=float, default=-1, help='stop when the robot reaches this GT arc [m]')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    run = Path(a.run)
    oe.set_grid_env(json.loads((run / 'perception_log/meta.json').read_text()))
    import cv2
    from line_follower import line_map as lm
    from line_follower.line_map import C0, RES
    from line_follower.perception.log import load as load_log
    from line_follower.planning import make_planner
    meta, d = load_log(run / 'perception_log')
    gmap, origin, job = oe.run_meta(run)
    gt = oe.Centerline(gmap['centerline'], origin)
    ov = {'map_mode': meta['settings'].get('map_mode') or 'legacy'}
    ov.update(oe.load_params(a.params))
    for kv in a.set:
        k, v = kv.split('=', 1)
        ov[k] = json.loads(v)
    node = oe.FakeNode(ov)
    node.map = oe.make_map(node)
    lm.WIDE_TURNS = bool(node.params.get('trace_wide', False))
    node.planner = make_planner(a.planner, node)
    hit = None
    for i in np.nonzero(d['used'])[0]:
        node.map.update(d['line'][i].astype(np.uint8) * 255, d['valid'][i].astype(np.uint8) * 255,
                        tuple(d['pose'][i]))
        node.pose = tuple(float(v) for v in d['pose'][i])
        node.travel = float(d['travel'][i])
        node.planner.replan()
        s = gt.track(node.pose[:2])
        if (a.s >= 0 and s >= a.s) or (a.frame >= 0 and i >= a.frame) \
                or (a.frame < 0 and a.s < 0 and node.t_point is not None):
            hit = i
            break
    if hit is None:
        print('no T accepted')
        return
    c = node.t_point or node.pose[:2]
    half = int(0.6 / RES)
    ci, cj = int(round(c[1] / RES)) + C0, int(round(c[0] / RES)) + C0
    sl = (slice(ci - half, ci + half), slice(cj - half, cj + half))
    img = np.zeros((2 * half, 2 * half, 3), np.uint8)
    img[node.map.seen[sl] > 0] = (60, 60, 60)
    img[node.map.grid[sl] > 0] = (255, 255, 255)

    def px(p):
        return (int(round(p[0] / RES)) + C0 - (cj - half), int(round(p[1] / RES)) + C0 - (ci - half))
    for a_, b_ in zip(gt.p[:-1], gt.p[1:]):
        cv2.line(img, px(a_), px(b_), (0, 160, 0), 1)
    for a_, b_ in zip(node.path[:-1], node.path[1:]):
        cv2.line(img, px(a_), px(b_), (0, 0, 255), 2)
    cv2.circle(img, px(node.pose[:2]), 5, (255, 80, 0), -1)
    if node.t_point:
        cv2.circle(img, px(node.t_point), 8, (0, 220, 255), 2)
    img = cv2.flip(img, 0)          # +y up
    img = cv2.resize(img, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
    cv2.putText(img, f'frame {hit} travel {node.travel:.2f} s {s:.2f}/{gt.s[-1]:.2f} end={node.path_end}',
                (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
    cv2.imwrite(a.out, img)
    print(f'frame {hit} travel {node.travel:.2f} s_robot {s:.2f} gt_len {gt.s[-1]:.2f} t_point {node.t_point} -> {a.out}')


if __name__ == '__main__':
    main()
