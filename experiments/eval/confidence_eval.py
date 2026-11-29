#!/usr/bin/env python3
"""Is 'how many times / how near a line cell was seen' a usable confidence for path_map?

Final V8 maps rebuilt from replay perception logs; alongside the map, every cell keeps how many
frames saw it as line, how many saw it empty, and the nearest distance it was seen as line from.
Line cells of the final map are bucketed by those and scored against the painted ink (2 cm
tolerance as perception_map_eval): precision per bucket and the share of line cells in it.

    PYTHONPATH=src/line_follower python3 experiments/eval/confidence_eval.py RUNS_DIR [RUNS_DIR ...]
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hill_zone_eval as H  # noqa: E402
import perception_map_eval as pme  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.line_map import C0, PATCH, RES, SIZE, LineMap  # noqa: E402
from line_follower.perception.log import load  # noqa: E402

V8 = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3)
HIT_B = [(1, 2), (3, 5), (6, 15), (16, 10 ** 6)]
NEAR_B = [(0.0, 0.5), (0.5, 0.8), (0.8, 1.05), (1.05, 2.0)]


def main(dirs):
    rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
    xr, _ = vision.bev_to_robot(cols + 0.0, rows + 0.0)
    xr = xr.astype(np.float32)
    tot = {}
    for d0 in dirs:
        for r in sorted(Path(d0).iterdir()):
            if not (r / 'perception_log').exists():
                continue
            job = json.loads((r / 'job.json').read_text())
            meta, _, _ = H.load_map(job)
            ink, _, _ = pme.ground_truth(meta)
            tol = meta.get('line_width_m', 0.02) / 2 + 0.01
            _, d = load(r / 'perception_log')
            lm = LineMap(**V8)
            hits = np.zeros((SIZE, SIZE), np.uint16)
            empt = np.zeros((SIZE, SIZE), np.uint16)
            near = np.full((SIZE, SIZE), 9.0, np.float32)
            for i in np.nonzero(d['used'])[0]:
                line = (d['line'][i] * 255).astype(np.uint8)
                valid = (d['valid'][i] * 255).astype(np.uint8)
                px, py, th = d['pose'][i]
                lm.update(line, valid, (px, py, th))
                ox = int(round(px / RES)) + C0 - PATCH // 2
                oy = int(round(py / RES)) + C0 - PATCH // 2
                c, s = math.cos(th), math.sin(th)
                ax, ay = vision.X_FAR, vision.Y_HALF
                tx, ty = px / RES + C0 - ox, py / RES + C0 - oy
                m = np.float32([[s, -c, (c * ax - s * ay) / RES + tx], [-c, -s, (s * ax + c * ay) / RES + ty]])
                ob = cv2.warpAffine(line, m, (PATCH, PATCH), flags=cv2.INTER_LINEAR) > 100
                se = cv2.warpAffine(valid, m, (PATCH, PATCH), flags=cv2.INTER_NEAREST) > 0
                dist = cv2.warpAffine(xr, m, (PATCH, PATCH), flags=cv2.INTER_NEAREST)
                w = np.s_[oy:oy + PATCH, ox:ox + PATCH]
                hits[w] += (ob & se)
                empt[w] += (~ob & se)
                nw = near[w]
                upd = ob & se & (dist < nw)
                nw[upd] = dist[upd]
            ii, jj = np.nonzero(lm.grid > 0)
            o = job['odom_origin']
            cc, ss = math.cos(o[2]), math.sin(o[2])
            x, y = (jj - C0) * RES, (ii - C0) * RES
            xy = np.column_stack((o[0] + cc * x - ss * y, o[1] + ss * x + cc * y))
            good = pme.segment_distance(xy, ink) <= tol
            h, nr = hits[ii, jj], near[ii, jj]
            for a, (h0, h1) in enumerate(HIT_B):
                for b, (n0, n1) in enumerate(NEAR_B):
                    sel = (h >= h0) & (h <= h1) & (nr >= n0) & (nr < n1)
                    t = tot.setdefault((a, b), [0, 0])
                    t[0] += int((sel & good).sum())
                    t[1] += int(sel.sum())
            print(r.name, flush=True)
    allc = sum(v[1] for v in tot.values())
    print('precision (share of all line cells) by times seen as line x nearest distance seen from')
    print('| times seen | ' + ' | '.join(f'nearest {n0}-{n1} m' for n0, n1 in NEAR_B) + ' |')
    print('|---|' + '---|' * len(NEAR_B))
    for a, (h0, h1) in enumerate(HIT_B):
        cells = []
        for b in range(len(NEAR_B)):
            g, n = tot[(a, b)]
            cells.append(f'{g / n:.3f} ({100 * n / allc:.1f} %)' if n else '-')
        print(f'| {h0}-{h1 if h1 < 10 ** 6 else "+"} | ' + ' | '.join(cells) + ' |')


if __name__ == '__main__':
    main(sys.argv[1:])
