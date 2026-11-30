"""Final maps from replay perception logs with the logged poses re-integrated under odometry errors
(distance scale, gyro scale, heading drift), to see whether a map rule suffers more from drift.

  python3 experiments/eval/odom_drift_eval.py <replay runs dir> [scale] [gyro] [drift_deg_min]
"""
import json
import math
import statistics as st
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hill_zone_eval as H  # noqa: E402
import perception_map_eval as pme  # noqa: E402
from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.perception.log import load  # noqa: E402

RULES = {'V7': {}, 'V8': dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3)}


def drifted(t, pose, scale, gyro, drift):
    out = pose.copy()
    x, y, yaw = pose[0]
    for i in range(1, len(pose)):
        dx, dy = pose[i, 0] - pose[i - 1, 0], pose[i, 1] - pose[i - 1, 1]
        dyaw = math.remainder(pose[i, 2] - pose[i - 1, 2], math.tau)
        heading = math.atan2(dy, dx) - pose[i - 1, 2]          # motion direction in the body frame
        yaw_mid = yaw + 0.5 * dyaw * (1 + gyro)
        ds = math.hypot(dx, dy) * (1 + scale)
        x += ds * math.cos(yaw_mid + heading)
        y += ds * math.sin(yaw_mid + heading)
        yaw += dyaw * (1 + gyro) + drift * (t[i] - t[i - 1])
        out[i] = (x, y, yaw)
    return out


def main(runs, scale, gyro, drift):
    res = {k: [] for k in RULES}
    for r in sorted(Path(runs).iterdir()):
        if not (r / 'perception_log').exists():
            continue
        job = json.loads((r / 'job.json').read_text())
        meta, _, _ = H.load_map(job)
        ink, cent, _ = pme.ground_truth(meta)
        tol = meta.get('line_width_m', 0.02) / 2 + 0.01
        _, d = load(r / 'perception_log')
        t = np.asarray(d['t'], float)
        pose = drifted(t, np.asarray(d['pose'], float), scale, gyro, drift)
        idx = np.nonzero(d['used'])[0]
        o = job['odom_origin']
        c, s = math.cos(o[2]), math.sin(o[2])
        row = [r.name]
        for name, kw in RULES.items():
            lm = LineMap(**kw)
            for i in idx:
                lm.update((d['line'][i] * 255).astype(np.uint8), (d['valid'][i] * 255).astype(np.uint8), pose[i])
            rr, cc = np.nonzero(lm.grid > 0)
            x, y = (cc - C0) * RES, (rr - C0) * RES
            xy = np.column_stack((o[0] + c * x - s * y, o[1] + s * x + c * y))
            prec = (pme.segment_distance(xy, ink) <= tol).mean()
            cov = (cKDTree(xy).query(cent)[0] <= tol).mean()
            res[name].append((cov, prec))
            row.append(f'{name} {cov:.3f}/{prec:.3f}')
        print(' | '.join(row), flush=True)
    for name, v in res.items():
        print(f'{name} scale {scale:+.3f} gyro {gyro:+.3f} drift {math.degrees(drift) * 60:.2f} deg/min: '
              f'coverage {st.mean(a for a, _ in v):.3f} precision {st.mean(b for _, b in v):.3f}')


if __name__ == '__main__':
    a = sys.argv
    main(a[1], float(a[2]) if len(a) > 2 else 0.0, float(a[3]) if len(a) > 3 else 0.0,
         math.radians(float(a[4]) / 60.0) if len(a) > 4 else 0.0)
