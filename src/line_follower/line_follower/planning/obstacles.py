"""Obstacles for the planner: remembered in odom, and a local path that steers around them.

Input (any of, whichever perception provides; none is required):
  * robot-frame detections (x forward, y left, radius [m]) — e.g. /perception/obstacles
    (line_follower_interfaces/ObstacleArray), converted to odom with the pose at arrival;
  * a BEV obstacle mask in the camera BEV grid (PerceptionOutput.obstacle, vision.X_FAR /
    Y_HALF / RES), split into blobs.
Output: avoid_path() bends the planned path sideways around every obstacle it would touch
(robot half width + margin), with smooth ramps in and out, then back onto the line.

Pure numpy / math, no ROS: the planner feeds it; tests run without ROS.
"""
import math

import numpy as np


class ObstacleMemory:
    """Obstacles in odom. Detections of the same obstacle (within MERGE) are averaged."""

    MERGE = 0.12        # [m] same obstacle
    TTL = 20.0          # [s] forgotten when not seen again for this long
    FAR = 3.0           # [m] forgotten when this far from the robot

    def __init__(self):
        self.items = []     # dicts: x, y, r, conf, t (last seen), n (detections)

    def add_robot_frame(self, dets, pose, now):
        """dets: iterable of (x, y, r[, conf]) in the robot frame at `pose` (odom x, y, yaw)."""
        px, py, th = pose
        c, s = math.cos(th), math.sin(th)
        for d in dets:
            x, y, r = float(d[0]), float(d[1]), float(d[2])
            conf = float(d[3]) if len(d) > 3 else 1.0
            ox, oy = px + c * x - s * y, py + s * x + c * y
            self._add(ox, oy, r, conf, now)

    def add_bev_mask(self, mask, pose, now, x_far, y_half, res, min_cells=12):
        """BEV obstacle mask (row 0 = x_far ahead, col 0 = +y_half) -> blobs -> detections."""
        import cv2
        m = (np.asarray(mask) > 0).astype(np.uint8)
        if not m.any():
            return
        n, lab, stats, cent = cv2.connectedComponentsWithStats(m, connectivity=8)
        dets = []
        for k in range(1, n):
            if stats[k, cv2.CC_STAT_AREA] < min_cells:
                continue
            rows, cols = np.nonzero(lab == k)
            xs = x_far - (rows + 0.5) * res
            ys = y_half - (cols + 0.5) * res
            cx, cy = float(xs.mean()), float(ys.mean())
            r = float(np.max(np.hypot(xs - cx, ys - cy))) + res
            dets.append((cx, cy, r, 1.0))
        self.add_robot_frame(dets, pose, now)

    def _add(self, x, y, r, conf, now):
        for it in self.items:
            if math.hypot(it['x'] - x, it['y'] - y) < self.MERGE + 0.5 * (it['r'] + r):
                n = it['n']
                it['x'] = (it['x'] * n + x) / (n + 1)
                it['y'] = (it['y'] * n + y) / (n + 1)
                it['r'] = max(it['r'] * 0.8, r)      # keep the larger extent, slowly
                it['conf'] = max(it['conf'], conf)
                it['t'] = now
                it['n'] = min(n + 1, 20)
                return
        self.items.append({'x': x, 'y': y, 'r': r, 'conf': conf, 't': now, 'n': 1})

    def forget(self, pose, now):
        px, py = pose[0], pose[1]
        self.items = [it for it in self.items
                      if now - it['t'] <= self.TTL and math.hypot(it['x'] - px, it['y'] - py) <= self.FAR]

    def list(self):
        return [(it['x'], it['y'], it['r']) for it in self.items]


def _smooth(u):
    u = np.clip(u, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def avoid_path(path, obstacles, robot_half=0.16, margin=0.05, max_offset=0.36,
               ramp_in=0.35, ramp_out=0.30, ahead=1.6):
    """Bend `path` (odom points, nearest first) around `obstacles` (odom (x, y, r)).

    For each obstacle the path would pass closer than r + robot_half + margin, the path is
    shifted along its normal by just enough (capped at max_offset) to the side away from the
    obstacle (left when it sits right on the line), fully over the obstacle's length and with
    smoothstep ramps of ramp_in before / ramp_out after. Returns (new_path, n_obstacles_used).
    """
    if len(path) < 3 or not obstacles:
        return list(path), 0
    p = np.asarray(path, float)
    seg = np.hypot(*np.diff(p, axis=0).T)
    acc = np.concatenate(([0.0], np.cumsum(seg)))
    # unit tangents / left normals per point (central differences)
    t = np.gradient(p, axis=0)
    t /= np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)[:, None]
    nrm = np.column_stack((-t[:, 1], t[:, 0]))
    offset = np.zeros(len(p))
    used = 0
    for ox, oy, r in obstacles:
        d = np.hypot(p[:, 0] - ox, p[:, 1] - oy)
        k = int(np.argmin(d))
        s_o = acc[k]
        if s_o > ahead:
            continue
        lat = float((ox - p[k, 0]) * nrm[k, 0] + (oy - p[k, 1]) * nrm[k, 1])   # + = obstacle left
        along = float((ox - p[k, 0]) * t[k, 0] + (oy - p[k, 1]) * t[k, 1])
        if (k == 0 and along < -r) or (k == len(p) - 1 and along > r + 0.1):
            continue                                   # beside the path's ends, not on it
        clear = r + robot_half + margin
        if abs(lat) >= clear:
            continue
        side = -1.0 if lat > 0 else 1.0                # move away; on the line -> left
        if abs(lat) < 1e-3:
            side = 1.0
        want = side * min(clear - abs(lat) if side * lat <= 0 else clear + abs(lat), max_offset)
        half = r + 0.10                                # obstacle length + robot nose / tail
        a0, a1 = s_o - half - ramp_in, s_o - half
        b0, b1 = s_o + half, s_o + half + ramp_out
        w = np.where(acc < a1, _smooth((acc - a0) / max(a1 - a0, 1e-6)),
                     np.where(acc <= b0, 1.0, 1.0 - _smooth((acc - b0) / max(b1 - b0, 1e-6))))
        cand = want * w
        offset = np.where(np.abs(cand) > np.abs(offset), cand, offset)
        used += 1
    if not used:
        return list(path), 0
    q = p + offset[:, None] * nrm
    return [tuple(v) for v in q], used
