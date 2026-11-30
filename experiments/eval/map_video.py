#!/usr/bin/env python3
"""Map-building video of Isaac runs: per run, the robot camera and the 3 m follow view (as
compare_video.py) on the left, the whole mat on the right - the perception map growing (black),
the camera footprint written this frame (blue tint) and the line it saw (green), the painted route
(orange), the path (blue) and the share of the route already in the map. Several runs are played
one after another into one file.

    PYTHONPATH=src/line_follower python3 experiments/eval/map_video.py OUT.mp4 RUN [RUN ...] [--speed 2]
"""
import argparse
import math
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

from compare_video import BLUE, GREEN, INK, ORANGE, PANEL, TINT, Run
from line_follower.line_map import C0, RES

OV = 1080 - 40           # overview panel size [px]


def route_points(route, step=0.01):
    seg = np.hypot(*np.diff(route, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    f = np.arange(0, s[-1], step)
    return np.column_stack([np.interp(f, s, route[:, 0]), np.interp(f, s, route[:, 1])])


class MapRun(Run):
    def __init__(self, run):
        super().__init__(run, Path(run).name)
        self.rp = route_points(self.route)
        self.mapped = 0.0

    def ov_px(self, x, y):
        x0, y0, x1, y1 = self.bounds
        s = OV / max(x1 - x0, y1 - y0)
        return int((x - x0) * s), int(OV - (y - y0) * s)

    def overview(self, k):
        x0, y0, x1, y1 = self.bounds
        n = int(round((x1 - x0) / RES))
        g = self.map.grid[C0 + int(round(y0 / RES)):C0 + int(round(y0 / RES)) + n,
                          C0 + int(round(x0 / RES)):C0 + int(round(x0 / RES)) + n] > 0
        pan = np.full((OV, OV, 3), 252, np.uint8)
        s = OV / (x1 - x0)
        if self.cur is not None:
            valid, line = self.d['valid'][self.cur], self.d['line'][self.cur]
            px, py, th = self.d['pose'][self.cur]
            c, sn = math.cos(th), math.sin(th)
            X = px + c * self.xr - sn * self.yr
            Y = py + sn * self.xr + c * self.yr
            u = ((X - x0) * s).astype(int)
            v = (OV - (Y - y0) * s).astype(int)
            ok = (u >= 0) & (u < OV) & (v >= 0) & (v < OV)
            pan[v[valid & ok], u[valid & ok]] = TINT
        big = cv2.resize(np.flipud(g.astype(np.uint8)), (OV, OV), interpolation=cv2.INTER_NEAREST) > 0
        pan[big] = INK
        if self.cur is not None:
            m = line & ok
            pan[v[m], u[m]] = GREEN
        cv2.polylines(pan, [np.array([self.ov_px(*p) for p in self.route], np.int32)], False, ORANGE, 1, cv2.LINE_AA)
        if self.path:
            cv2.polylines(pan, [np.array([self.ov_px(p[0], p[1]) for p in self.path], np.int32)], False, BLUE, 2,
                          cv2.LINE_AA)
            x, y, _ = self.path[-1]
            cv2.circle(pan, self.ov_px(x, y), 7, BLUE, -1, cv2.LINE_AA)
        if k % 15 == 0 and g.any():
            ii, jj = np.nonzero(g)
            cells = np.column_stack(((jj + 0.5) * RES + x0, (ii + 0.5) * RES + y0))
            self.mapped = float((cKDTree(cells).query(self.rp)[0] <= 0.015).mean())
        cv2.rectangle(pan, (0, 0), (OV, 40), (252, 252, 252), -1)
        cv2.putText(pan, f'whole mat {x1 - x0:.1f} x {y1 - y0:.1f} m   route already in the map: {100 * self.mapped:.0f} %',
                    (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.75, INK, 2, cv2.LINE_AA)
        return pan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--speed', type=float, default=2.0)
    ap.add_argument('--tail', type=float, default=2.0, help='seconds of sim time shown after the run ends')
    a = ap.parse_args()
    W, H = 640 + 20 + OV, 1080
    w = None
    for run in a.runs:
        r = MapRun(run)
        if w is None:
            w = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*'mp4v'), r.fps, (W, H))
        step = max(1, int(round(a.speed)))
        total = int((r.end_t + a.tail) * r.fps)
        for k in range(total):
            t = k / r.fps
            left = r.frame(t)                                    # camera + 3 m follow view (reads every frame)
            if k % step:
                continue
            img = np.full((H, W, 3), 230, np.uint8)
            img[:left.shape[0], :640] = left[:H]
            img[40:40 + OV, 660:660 + OV] = r.overview(k)
            cv2.putText(img, f'{Path(run).name}  V8 + crest_guard   t = {t:4.1f} s   (x{step})', (660, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, INK, 2, cv2.LINE_AA)
            w.write(img)
    w.release()


if __name__ == '__main__':
    main()
