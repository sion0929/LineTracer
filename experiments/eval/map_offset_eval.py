"""How far the final map's line cells sit from the true centre line, in cm (the 2 cm precision
tolerance hides a 1 cm bias, and the grading limit is a 2 cm section mean).

For the V8 final map of every replay run: cells within 3 cm of the painted centre lines; reports the
mean / median / p95 of their distance [cm] and the share beyond 1 cm.

  python3 experiments/eval/map_offset_eval.py <label>=<replay runs dir> [...]
"""
import json
import math
import statistics as st
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hill_zone_eval as H  # noqa: E402
import perception_map_eval as pme  # noqa: E402
from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.perception.log import load  # noqa: E402

V8 = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3)


def run_offsets(r):
    job = json.loads((r / 'job.json').read_text())
    meta, _, _ = H.load_map(job)
    ink, _, _ = pme.ground_truth(meta)
    _, d = load(r / 'perception_log')
    lm = LineMap(**V8)
    for i in np.nonzero(d['used'])[0]:
        lm.update((d['line'][i] * 255).astype(np.uint8), (d['valid'][i] * 255).astype(np.uint8), d['pose'][i])
    rr, cc = np.nonzero(lm.grid > 0)
    x, y = (cc - C0) * RES, (rr - C0) * RES
    o = job['odom_origin']
    c, s = math.cos(o[2]), math.sin(o[2])
    xy = np.column_stack((o[0] + c * x - s * y, o[1] + s * x + c * y))
    dist = pme.segment_distance(xy, ink) * 100
    return dist[dist <= 3.0]


def main(args):
    for arg in args:
        label, runs = arg.split('=', 1)
        all_d, means = [], []
        for r in sorted(Path(runs).iterdir()):
            if (r / 'perception_log').exists():
                dd = run_offsets(r)
                all_d.append(dd)
                means.append(float(dd.mean()))
        d = np.concatenate(all_d)
        print(f'{label:14s} maps {len(means)}: mean {d.mean():.2f} cm, median {np.median(d):.2f}, '
              f'p95 {np.percentile(d, 95):.2f}, beyond 1 cm {(d > 1.0).mean():.3f}, '
              f'worst map mean {max(means):.2f}', flush=True)


if __name__ == '__main__':
    main(sys.argv[1:])
