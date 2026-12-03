"""Local path for control: the planned path with, per point, where it comes from and how sure
planning is, a predicted continuation into ground not seen yet, and a speed limit.

Published (additively, /lf/path is unchanged) as line_follower_interfaces/LocalPath on
/lf/local_path, robot base frame. Point source / confidence (PathPoint):
  SOURCE_OBSERVED        1.0   on a line the camera has seen (map line within 1.5 cm)
  SOURCE_MEMORY_UPDATED  0.6   remembered / bridged across ground with no line drawn
                         0.4 -> 0.1  predicted continuation past the path end into ground
                                     not seen yet (last curvature kept), up to PREDICT_LEN.
                                     Only into ground the camera has NOT seen (blind zone, past a
                                     hill crest, outside the view): it stops at the first cell seen
                                     empty (seen_empty), where perception already knows there is
                                     no line, so the guess never overrides an observation.
speed_limit: the lowest of v_max, the braking distance to the end of what is known ('open'
paths), and the curvature limit sqrt(a_lat / kappa) (kappa: largest over the next 0.8 m, on the
path resampled every 3 cm).
mode: VISION_TRACKING when most of the first 15 points are on a seen line, else MEMORY_TRACKING.
Pure geometry here (build(), mode()); the ROS message is filled by JudgePlanner.
"""
import math

import numpy as np

OBSERVED, MEMORY = 0, 1
VISION_TRACKING, MEMORY_TRACKING = 0, 1        # DriveMode values


def _curvature_tail(p, n=6):
    """Heading and signed curvature at the end of path p (N x 2)."""
    k = max(0, len(p) - 1 - n)
    a, m, b = p[k], p[(k + len(p) - 1) // 2], p[-1]
    h1 = math.atan2(m[1] - a[1], m[0] - a[0])
    h2 = math.atan2(b[1] - m[1], b[0] - m[0])
    ds = max(1e-6, 0.5 * (math.hypot(*(m - a)) + math.hypot(*(b - m))))
    dh = (h2 - h1 + math.pi) % (2 * math.pi) - math.pi
    return h2, dh / ds


def max_curvature(p, ahead=0.8, step=0.03, half=2):
    """Largest |curvature| over the first `ahead` metres of path p (N x 2): the path is first
    resampled every `step` m (the planner's points are 2 cm apart but jump where it bridges a
    gap, which would read as a kink), then heading change over +-half*step."""
    if len(p) < 2:
        return 0.0
    acc = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))))
    L = min(acc[-1], ahead + half * step)
    if L < 2 * half * step + step:
        return 0.0
    s = np.arange(0.0, L + 1e-9, step)
    q = np.column_stack((np.interp(s, acc, p[:, 0]), np.interp(s, acc, p[:, 1])))
    h = np.arctan2(np.diff(q[:, 1]), np.diff(q[:, 0]))          # heading of each segment
    n = 2 * half
    if len(h) <= n:
        return 0.0
    dh = (h[n:] - h[:-n] + np.pi) % (2 * np.pi) - np.pi
    return float(np.max(np.abs(dh)) / (n * step))


def build(path, path_end, on_line, predict_len=0.25, step=0.02, v_max=0.25, v_min=0.06,
          a_lat=0.25, a_dec=0.3, kappa_max=8.0, curve_ahead=0.8, seen_empty=None,
          point_conf=None, pred_conf=None):
    """path: odom points (nearest first). on_line: per-point bools, or a callable
    on_line(x, y) -> bool (map line within 1.5 cm). seen_empty: callable (x, y) -> bool, True
    where the camera has seen the ground and found no line; the prediction stops there.
    point_conf(src, x, y) / pred_conf(x, y): optional calibrated confidence callables (judge
    2.6); None keeps the constants below bit-identically.
    Returns dict(points=[(x, y, source, confidence)], predicted=n, cut=bool, speed_limit=v)."""
    pts = []
    p = np.asarray(path, float)
    if callable(on_line):
        on_line = [on_line(x, y) for x, y in path]
    for i, (x, y) in enumerate(path):
        src = OBSERVED if on_line[i] else MEMORY
        conf = 1.0 if on_line[i] else 0.6
        if point_conf is not None:
            v = point_conf(x, y, src)
            if v is not None:
                conf = float(v)
        pts.append((x, y, src, conf))
    n_pred = 0
    cut = False
    if path_end == 'open' and len(p) >= 4:
        h, kappa = _curvature_tail(p)
        kappa = max(-kappa_max, min(kappa_max, kappa))
        x, y = p[-1]
        steps = int(round(predict_len / step))
        for i in range(1, steps + 1):
            h += kappa * step
            x += step * math.cos(h)
            y += step * math.sin(h)
            if seen_empty is not None and seen_empty(x, y):
                cut = True                       # seen and empty: no guessing over an observation
                break
            conf = 0.4 - 0.3 * (i - 1) / max(1, steps - 1)
            if pred_conf is not None:
                v = pred_conf(x, y)
                if v is not None:
                    conf = float(v)
                else:
                    conf = round(conf, 3)
            pts.append((x, y, MEMORY, round(conf, 3)))
            n_pred += 1
    # speed limit
    known = 0.0
    if len(p) >= 2:
        known = float(np.sum(np.hypot(*np.diff(p, axis=0).T)))
    v = v_max
    if path_end == 'open':
        v = min(v, math.sqrt(v_min * v_min + 2.0 * a_dec * max(0.0, known - 0.10)))
    k = max_curvature(p, curve_ahead)
    if k > 1e-3:
        v = min(v, max(v_min, math.sqrt(a_lat / k)))
    return {'points': pts, 'predicted': n_pred, 'cut': cut, 'speed_limit': max(v_min, v)}


def mode(local, n=15, share=0.6):
    """DriveMode hint: VISION_TRACKING when >= share of the first n points are on a seen line."""
    near = [src for (_, _, src, _) in local['points'][:n]]
    return VISION_TRACKING if near and near.count(OBSERVED) >= share * len(near) else MEMORY_TRACKING
