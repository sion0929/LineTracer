"""Double lines at revisited places: final maps from replay perception logs with the logged poses
re-integrated under odometry errors (as odom_drift_eval.py), probed only where the robot passed the same
painted line twice (crossings, shared stretches). Odometry frame, so a map that is shifted as a whole
does not count - only a second, parallel copy of a line does.

Test points: route centre-line points (1 cm apart along the route) seen from two passes (robot within
0.5 m, passes > 5 s apart), with no other stretch of the route within 11 cm (route points that close but
more than 25 cm away along the route: crossings, close parallels), so the probe can only meet this line.
At each point a probe of +-8 cm across the line, centred between where the two passes put that point,
counts the runs of line cells (gap >= 2 cm splits runs). 'double' = 2 or more runs.

Run directories with a job.json are replays of generated maps (route = the map's centre line); without
one they are closed-loop runs on the official track (route = experiments/gt.npy, Isaac odom = world).

  python3 experiments/eval/revisit_eval.py <runs dir> [scale] [gyro] [drift_deg_min]

(2026-11-29: the first version picked 'another stretch' by index distance in ground_truth()'s point
list, which is sorted by x then y, not along the line - it dropped most points on lines running along x.)
"""
import json
import math
import os
import re
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hill_zone_eval as H  # noqa: E402
import perception_map_eval as pme  # noqa: E402
from odom_drift_eval import RULES, drifted  # noqa: E402
from line_follower.line_map import C0, PATCH, RES, SIZE, LineMap  # noqa: E402
from line_follower.perception.log import load  # noqa: E402

NEAR, GAP_S, HALF, SPLIT = 0.5, 5.0, 0.08, 0.02
AGES = [a for a in os.environ.get('REVISIT_AGES', '').split(',') if a]   # trial rules, e.g. 3 or 3cap204
MARGINS = [int(m) for m in os.environ.get('REVISIT_MARGINS', '').split(',') if m]   # trial V8 map_near_margin


class AgedLineMap(LineMap):
    """Trial: near priority expires age_m of travel after a cell was first written, so a later pass
    (revisit after a loop) rewrites it like V7 while one pass keeps the V8 protection."""

    def __init__(self, age_m, cap=0, **kw):
        super().__init__(**kw)
        self.age = int(age_m * 100)
        self.cap = cap          # expired cells keep this much protection (0: none, like V7)
        self.stamp = np.zeros((SIZE, SIZE), np.int32)
        self.travel_cm = 0
        self._last = None

    def update(self, bev_mask, bev_valid, pose, **kw):
        if self._last is not None:
            self.travel_cm += int(round(100 * math.hypot(pose[0] - self._last[0], pose[1] - self._last[1])))
        self._last = pose
        ox = int(round(pose[0] / RES)) + C0 - PATCH // 2
        oy = int(round(pose[1] / RES)) + C0 - PATCH // 2
        if ox < 0 or oy < 0 or ox + PATCH > SIZE or oy + PATCH > SIZE:
            return None
        w = np.s_[oy:oy + PATCH, ox:ox + PATCH]
        near, stamp = self.near[w], self.stamp[w]
        old = (near > 0) & (self.travel_cm - stamp > self.age)
        near[old] = np.minimum(near[old], self.cap)
        out = super().update(bev_mask, bev_valid, pose, **kw)
        fresh = (near > 0) & ((stamp == 0) | old)
        stamp[fresh] = max(self.travel_cm, 1)
        return out


def make_map(name, kw):
    m = re.fullmatch(r'V8age([\d.]+)(?:cap(\d+))?', name)
    if m:
        return AgedLineMap(float(m.group(1)), int(m.group(2) or 0), **kw)
    return LineMap(**kw)


def se2(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s, p[0]], [s, c, p[1]], [0.0, 0.0, 1.0]])


def route_points(poly, step=0.01):
    """Ordered route polyline -> (points every `step` m along it, arc length of each)."""
    poly = np.asarray(poly, float)[:, :2]
    seg = np.hypot(*np.diff(poly, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    f = np.arange(0.0, s[-1], step)
    return np.column_stack([np.interp(f, s, poly[:, 0]), np.interp(f, s, poly[:, 1])]), f


def test_points(cent, arc, t, pose_w):
    """(index into cent, frame of pass 1, frame of pass 2, tangent) for route points seen on two passes."""
    tree = cKDTree(pose_w[:, :2])
    tan = np.gradient(cent, axis=0)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True) + 1e-9
    # another stretch of the route within reach of the probe (crossings, close parallels): a second
    # run there is the track, not a double line
    ctree = cKDTree(cent)
    out = []
    for k in range(0, len(cent), 3):
        if any(abs(arc[j] - arc[k]) > 0.25 for j in ctree.query_ball_point(cent[k], HALF + 0.03)):
            continue
        idx = sorted(tree.query_ball_point(cent[k], NEAR))
        if not idx:
            continue
        passes, cur = [], [idx[0]]
        for i in idx[1:]:
            if t[i] - t[cur[-1]] > GAP_S:
                passes.append(cur)
                cur = []
            cur.append(i)
        passes.append(cur)
        if len(passes) < 2:
            continue
        best = [min(p, key=lambda i: np.hypot(*(pose_w[i, :2] - cent[k]))) for p in passes[:2]]
        out.append((k, best[0], best[1], tan[k]))
    return out


def runs_on_probe(grid, centre, normal):
    s = np.arange(-HALF, HALF + 1e-9, RES / 2)
    pts = centre[None, :] + s[:, None] * normal[None, :]
    cc = np.round(pts[:, 0] / RES + C0).astype(int)
    rr = np.round(pts[:, 1] / RES + C0).astype(int)
    ok = (rr >= 0) & (rr < grid.shape[0]) & (cc >= 0) & (cc < grid.shape[1])
    on = np.zeros(len(s), bool)
    on[ok] = grid[rr[ok], cc[ok]] > 0
    runs, last = 0, None
    for i in np.nonzero(on)[0]:
        if last is None or s[i] - s[last] >= SPLIT:
            runs += 1
        last = i
    return runs


def main(runs, scale, gyro, drift):
    rules = dict(RULES)
    for a in AGES:
        rules[f'V8age{a}'] = RULES['V8']
    for m in MARGINS:
        rules[f'V8m{m}'] = dict(RULES['V8'], map_near_margin=m)
    tot = {k: [0, 0, 0] for k in rules}          # test points, double, missing
    for r in sorted(Path(runs).iterdir()):
        if not (r / 'perception_log').exists():
            continue
        if (r / 'job.json').exists():
            job = json.loads((r / 'job.json').read_text())
            meta, _, _ = H.load_map(job)
            cent, arc = route_points(meta['centerline'])
            O = se2(job['odom_origin'])
        else:                                   # closed loop on the official track: odom = world
            cent, arc = route_points(pme.official_centerline(pme.OFFICIAL_WORLDS[0]))
            O = np.eye(3)
        _, d = load(r / 'perception_log')
        t = np.asarray(d['t'], float)
        pose = np.asarray(d['pose'], float)
        dpose = drifted(t, pose, scale, gyro, drift)
        Oi = np.linalg.inv(O)
        pw = (O @ np.column_stack((pose[:, :2], np.ones(len(pose)))).T).T[:, :2]
        tps = test_points(cent, arc, t, pw)
        idx = np.nonzero(d['used'])[0]
        row = [f'{r.name} pts {len(tps)}']
        for name, kw in rules.items():
            lm = make_map(name, kw)
            for i in idx:
                lm.update((d['line'][i] * 255).astype(np.uint8), (d['valid'][i] * 255).astype(np.uint8), dpose[i])
            dbl = miss = 0
            for k, i1, i2, tan in tps:
                po = Oi @ np.array([cent[k, 0], cent[k, 1], 1.0])
                ends = []
                for i in (i1, i2):
                    T = se2(dpose[i]) @ np.linalg.inv(se2(pose[i]))
                    ends.append((T @ po)[:2])
                centre = 0.5 * (ends[0] + ends[1])
                tan_o = Oi[:2, :2] @ tan
                n = np.array([-tan_o[1], tan_o[0]])
                nr = runs_on_probe(lm.grid, centre, n)
                dbl += nr >= 2
                miss += nr == 0
            tot[name][0] += len(tps)
            tot[name][1] += dbl
            tot[name][2] += miss
            row.append(f'{name} double {dbl} missing {miss}')
        print(' | '.join(row), flush=True)
    for name, (n, dbl, miss) in tot.items():
        print(f'{name} scale {scale:+.3f} gyro {gyro:+.3f} drift {math.degrees(drift) * 60:.2f} deg/min: '
              f'revisit points {n}, double {dbl / max(n, 1):.3f}, missing {miss / max(n, 1):.3f}')


if __name__ == '__main__':
    a = sys.argv
    main(a[1], float(a[2]) if len(a) > 2 else 0.0, float(a[3]) if len(a) > 3 else 0.0,
         math.radians(float(a[4]) / 60.0) if len(a) > 4 else 0.0)
