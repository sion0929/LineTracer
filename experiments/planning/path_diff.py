#!/usr/bin/env python3
"""Where do two planners disagree on the same perception log? Replays the log once into one
LineMap and runs both planners side by side; prints the frames where their paths (first 0.5 m)
differ by more than --tol, with the robot's travel.

  python3 experiments/planning/path_diff.py out/plan_official_j2d/03_02 --a rule --b judge \
      --params src/line_follower/config/rule.yaml
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import offline_eval as oe  # noqa: E402


def head(path, length=0.5):
    if len(path) < 2:
        return np.zeros((0, 2))
    p = np.asarray(path, float)
    acc = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))))
    return p[acc <= length]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--a', default='rule')
    ap.add_argument('--b', default='judge')
    ap.add_argument('--params', default='')
    ap.add_argument('--tol', type=float, default=0.03)
    a = ap.parse_args()
    run = Path(a.run)
    oe.set_grid_env(json.loads((run / 'perception_log/meta.json').read_text()))
    from line_follower.perception.log import load
    from line_follower.planning import make_planner
    meta, d = load(run / 'perception_log')
    ov = {'map_mode': meta['settings'].get('map_mode') or 'legacy'}
    ov.update(oe.load_params(a.params))
    na, nb = oe.FakeNode(ov), oe.FakeNode(ov)
    na.map = nb.map = oe.make_map(na)          # one map, two planners
    pa, pb = make_planner(a.a, na), make_planner(a.b, nb)
    on, start = False, None
    for i in np.nonzero(d['used'])[0]:
        na.map.update(d['line'][i].astype(np.uint8) * 255, d['valid'][i].astype(np.uint8) * 255, tuple(d['pose'][i]))
        for n in (na, nb):
            n.pose = tuple(float(v) for v in d['pose'][i])
            n.travel = float(d['travel'][i])
        pa.replan()
        pb.replan()
        ha, hb = head(na.path), head(nb.path)
        if len(ha) == 0 or len(hb) == 0:
            diff = 0.0 if len(ha) == len(hb) else np.inf
        else:
            diff = max(oe.seg_dist(ha, hb).max() if len(hb) > 1 else np.inf,
                       oe.seg_dist(hb, ha).max() if len(ha) > 1 else np.inf)
        if diff > a.tol and not on:
            on, start = True, (int(i), float(d['travel'][i]))
        elif diff <= a.tol and on:
            on = False
            print(f'differ frames {start[0]}-{int(i)}  travel {start[1]:.2f}-{float(d["travel"][i]):.2f} m')
    if on:
        print(f'differ frames {start[0]}-end  travel {start[1]:.2f}- m (to the end of the log)')


if __name__ == '__main__':
    main()
