"""Gaps ahead at decision time in CLOSED-LOOP logs (official track).

For every k-th logged frame the map is rebuilt up to that frame (same frames, chosen map rules) and
the true centre line 0.05-0.6 m ahead of the robot (along the route) is checked: the longest run of
centre-line samples with no map cell within 1 cm is the gap. Planning bridges up to ~9 cm
(line_map.trace), so frames with a gap > 9 cm are the ones that can make it lose the line (the
first right-angle corner spins). Isaac odometry = world coordinates (official track, and generated
maps from their start pose: the route comes from the map named in result.json).

  python3 experiments/eval/closed_loop_gaps.py <run dir> [<run dir> ...]
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import perception_map_eval as pme  # noqa: E402
from line_follower.line_map import LineMap  # noqa: E402
from line_follower.perception.log import load  # noqa: E402

RULES = {'V8': dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3),
         'V8+edge8': dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_edge_guard=8)}


def route_of(run):
    """Route centre line every 1 cm: the generated map's (result.json 'map', Isaac odom = world from
    its start pose) or the official track's."""
    res = Path(run) / 'result.json'
    m = json.loads(res.read_text()).get('map', 'official') if res.exists() else 'official'
    if m.endswith('.json'):
        route = np.asarray(json.loads(Path(m).read_text())['centerline'], float)[:, :2]
    else:
        route = np.asarray(pme.official_centerline(pme.OFFICIAL_WORLDS[0]))[:, :2]
    seg = np.hypot(*np.diff(route, axis=0).T)
    s_route = np.concatenate([[0], np.cumsum(seg)])
    fine = np.arange(0, s_route[-1], 0.01)
    pts = np.column_stack([np.interp(fine, s_route, route[:, 0]), np.interp(fine, s_route, route[:, 1])])
    return pts, cKDTree(pts)


def main(runs):
    total = {k: [0, 0] for k in RULES}
    for run in runs:
        pts, tree = route_of(run)
        _, d = load(Path(run) / 'perception_log')
        idx = np.nonzero(d['used'])[0]
        maps = {k: LineMap(**kw) for k, kw in RULES.items()}
        row = {k: [0, 0] for k in RULES}
        for n, i in enumerate(idx):
            for lm in maps.values():
                lm.update((d['line'][i] * 255).astype(np.uint8), (d['valid'][i] * 255).astype(np.uint8), d['pose'][i])
            if n % 3:
                continue
            x, y, _ = d['pose'][i]
            k0 = tree.query((x, y))[1]
            ahead = pts[k0 + 5:k0 + 60]
            if len(ahead) < 20:
                continue
            for k, lm in maps.items():
                miss = [not any(lm.hit(a + dx, b + dy) for dx in (-0.01, 0, 0.01) for dy in (-0.01, 0, 0.01))
                        for a, b in ahead]
                run_len = best = 0
                for m in miss:
                    run_len = run_len + 1 if m else 0
                    best = max(best, run_len)
                row[k][0] += best > 9
                row[k][1] += 1
        for k in RULES:
            total[k][0] += row[k][0]
            total[k][1] += row[k][1]
        print(Path(run).parent.name + '/' + Path(run).name,
              ' | '.join(f'{k} {row[k][0]}/{row[k][1]}' for k in RULES), flush=True)
    for k in RULES:
        print(f'{k:9s} frames with a gap > 9 cm ahead: {total[k][0]}/{total[k][1]} = {total[k][0] / max(1, total[k][1]):.4f}')


if __name__ == '__main__':
    main(sys.argv[1:])
