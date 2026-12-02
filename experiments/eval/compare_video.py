#!/usr/bin/env python3
"""Side-by-side driving video of two Isaac runs on the same map: the robot camera (camera.mp4,
--video-every 1) above, below (following the robot, 3 m) the camera footprint written this frame (blue tint, its
line cells green, view range printed), the perception map rebuilt up to that instant from the run's own
perception log (black), the painted route (orange), the path so far (blue) and the robot.

    PYTHONPATH=src/line_follower python3 experiments/eval/compare_video.py OUT.mp4 RUN_A "label A" RUN_B "label B" [--seconds 30]
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

from line_follower import vision
from line_follower.line_map import C0, RES, LineMap
from line_follower.perception.log import load

V8 = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3)
ORANGE, BLUE, INK = (52, 104, 235), (214, 120, 42), (11, 11, 11)     # BGR
PANEL = 600
VIEW = 3.0          # metres shown around the robot
TINT, GREEN = (250, 225, 190), (60, 170, 40)     # BGR: area this frame writes, line it saw


class Run:
    def __init__(self, run, label):
        self.label = label
        res = json.loads((Path(run) / 'result.json').read_text())
        self.res = res
        meta = json.loads(Path(res['map']).read_text())
        self.route = np.asarray(meta['centerline'])[:, :2]
        self.bounds = meta.get('mat_bounds', [0, 0, 3.3, 3.3])
        self.cap = cv2.VideoCapture(str(Path(run) / 'camera.mp4'))
        self.fps = self.cap.get(cv2.CAP_PROP_FPS) or 30.0
        _, self.d = load(Path(run) / 'perception_log')
        self.idx = list(np.nonzero(self.d['used'])[0])
        self.k = 0
        self.map = LineMap(**V8)
        self.path = []
        self.last = None
        self.view = (0.0, 0.0)
        self.cur = None
        bh, bw = self.d['valid'].shape[1:]          # this run's BEV (LF_X_NEAR may differ per run)
        rows, cols = np.mgrid[0:bh, 0:bw]
        self.xr, self.yr = vision.bev_to_robot(cols + 0.5, rows + 0.5)
        x_near = vision.X_FAR - bh * vision.RES
        gp = [(vision.X_FAR, vision.Y_HALF), (vision.X_FAR, -vision.Y_HALF), (x_near, -vision.Y_HALF),
              (x_near, vision.Y_HALF)]
        src = np.float32([vision.ground_to_image(x, y, math.radians(0.33)) for x, y in gp])
        dst = np.float32([[0, 0], [bw - 1, 0], [bw - 1, bh - 1], [0, bh - 1]])
        self.h_img = cv2.getPerspectiveTransform(src, dst)     # camera image -> this run's BEV
        self.cam_area = []
        self.end_t = float(np.load(Path(run) / 'trajectory.npy')[-1, 0])

    def to_px(self, x, y):
        s = PANEL / VIEW
        return int((x - self.view[0]) * s), int(PANEL - (y - self.view[1]) * s)

    def frame(self, t):
        ok, cam = self.cap.read()
        if ok:
            self.last = cv2.resize(cam, (640, 480))
        cam = self.last.copy() if self.last is not None else np.zeros((480, 640, 3), np.uint8)
        on_hill = self.cur is not None and (int(self.d['slope'][self.cur]) > 0 or float(self.d['elev'][self.cur]) > 0.01)
        if on_hill:
            # on a ramp / the deck the BEV comes from the IMU height model, not the flat-ground
            # homography: drawing it back with the flat one would put it in the wrong image rows
            cv2.rectangle(cam, (380, 440), (640, 480), (252, 252, 252), -1)
            cv2.putText(cam, 'hill: height model (no overlay)', (386, 466), cv2.FONT_HERSHEY_SIMPLEX, 0.5, INK, 1,
                        cv2.LINE_AA)
        elif self.cur is not None:
            # area of the camera image this frame writes into the map (blue) and its line cells (green)
            vm = (self.d['valid'][self.cur] * 255).astype(np.uint8)
            lm_ = (self.d['line'][self.cur] * 255).astype(np.uint8)
            fl = cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP
            av = cv2.warpPerspective(vm, self.h_img, (640, 480), flags=fl) > 0
            al = cv2.warpPerspective(lm_, self.h_img, (640, 480), flags=fl) > 0
            cam[av] = (0.6 * cam[av] + 0.4 * np.array([235, 150, 40])).astype(np.uint8)
            cam[al] = (60, 200, 40)
            below = 480 - int(math.ceil(vision.ground_to_image(vision.X_FAR, 0.0, math.radians(0.33))[1]))
            cv2.rectangle(cam, (440, 440), (640, 480), (252, 252, 252), -1)
            cv2.putText(cam, f'used {av.sum() / (640 * below) * 100:.0f} % of image', (448, 466),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, INK, 1, cv2.LINE_AA)
        while self.k < len(self.idx) and self.d['t'][self.idx[self.k]] <= t:
            i = self.idx[self.k]
            self.map.update((self.d['line'][i] * 255).astype(np.uint8), (self.d['valid'][i] * 255).astype(np.uint8),
                            self.d['pose'][i])
            self.path.append(self.d['pose'][i])
            self.cur = i
            self.k += 1
        # follow view: VIEW m around the robot (north up)
        cx, cy = (self.path[-1][0], self.path[-1][1]) if self.path else (self.route[0][0], self.route[0][1])
        self.view = (cx - VIEW / 2, cy - VIEW / 2)
        n = int(VIEW / RES)
        i0, j0 = C0 + int(round(self.view[1] / RES)), C0 + int(round(self.view[0] / RES))
        g = self.map.grid[i0:i0 + n, j0:j0 + n] > 0
        panel = np.full((PANEL, PANEL, 3), 252, np.uint8)
        info = None
        if self.cur is not None:
            # the camera footprint of the latest frame (what it writes into the map) and its line cells
            valid, line = self.d['valid'][self.cur], self.d['line'][self.cur]
            px, py, th = self.d['pose'][self.cur]
            c, sn = math.cos(th), math.sin(th)
            X = px + c * self.xr - sn * self.yr
            Y = py + sn * self.xr + c * self.yr
            sc = PANEL / VIEW
            u = ((X - self.view[0]) * sc).astype(int)
            v = (PANEL - (Y - self.view[1]) * sc).astype(int)
            ok = (u >= 0) & (u < PANEL) & (v >= 0) & (v < PANEL)
            panel[v[valid & ok], u[valid & ok]] = TINT
            if valid.any():
                near, far = float(self.xr[valid].min()), float(self.xr[valid].max())
                side_w = float(np.abs(self.yr[valid]).max())
            else:
                near = far = side_w = 0.0
            info = (near, far, side_w, line & ok)
            u_, v_ = u, v
        big = cv2.resize(np.flipud(g.astype(np.uint8)), (PANEL, PANEL), interpolation=cv2.INTER_NEAREST) > 0
        panel[big] = INK
        if info is not None:
            m = info[3]
            panel[v_[m], u_[m]] = GREEN
        pts = np.array([self.to_px(*p) for p in self.route], np.int32)
        cv2.polylines(panel, [pts], False, ORANGE, 2, cv2.LINE_AA)
        if self.path:
            pp = np.array([self.to_px(p[0], p[1]) for p in self.path], np.int32)
            cv2.polylines(panel, [pp], False, BLUE, 3, cv2.LINE_AA)
            x, y, th = self.path[-1]
            a, b = self.to_px(x, y), self.to_px(x + 0.15 * math.cos(th), y + 0.15 * math.sin(th))
            cv2.circle(panel, a, 8, BLUE, -1, cv2.LINE_AA)
            cv2.arrowedLine(panel, a, b, BLUE, 3, cv2.LINE_AA, tipLength=0.3)
        cv2.rectangle(panel, (0, PANEL - 50), (PANEL, PANEL), (252, 252, 252), -1)
        cv2.putText(panel, 'black: map  green: line seen now  blue area: view written now', (8, PANEL - 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, INK, 1, cv2.LINE_AA)
        cv2.putText(panel, 'orange: real line  blue: robot', (8, PANEL - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, INK, 1,
                    cv2.LINE_AA)
        if info is not None:
            col = INK if info[1] > 1.0 else (40, 40, 220)
            txt = (f'view: ahead {info[0]:.2f}-{info[1]:.2f} m, sides +-{info[2]:.2f} m' if info[1] > 0
                   else 'view: nothing written this frame')
            cv2.putText(panel, txt, (8, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2, cv2.LINE_AA)
        done = t > self.end_t
        side = np.full((480 + PANEL, 640, 3), 252, np.uint8)
        side[:480] = cam
        side[480:, 20:20 + PANEL] = panel
        cv2.rectangle(side, (0, 0), (640, 34), (252, 252, 252), -1)
        cv2.putText(side, self.label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.75, INK, 2, cv2.LINE_AA)
        if done:
            msg = 'FINISHED' if self.res['reason'] == 'finished' else f"OFF THE LINE at {self.res['progress_m']:.1f} m"
            col = (40, 140, 40) if self.res['reason'] == 'finished' else (40, 40, 220)
            cv2.rectangle(side, (0, 440), (640, 480), col, -1)
            cv2.putText(side, msg, (12, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
        return side


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('run_a')
    ap.add_argument('label_a')
    ap.add_argument('run_b')
    ap.add_argument('label_b')
    ap.add_argument('--seconds', type=float, default=30.0)
    a = ap.parse_args()
    runs = [Run(a.run_a, a.label_a), Run(a.run_b, a.label_b)]
    fps = runs[0].fps
    w = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*'mp4v'), fps, (1290, 480 + PANEL))
    for k in range(int(a.seconds * fps)):
        t = k / fps
        f = [r.frame(t) for r in runs]
        img = np.full((480 + PANEL, 1290, 3), 200, np.uint8)
        img[:, :640], img[:, 650:] = f
        cv2.rectangle(img, (500, 0), (640, 34), (252, 252, 252), -1)
        cv2.putText(img, f't = {t:4.1f} s', (510, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, INK, 2, cv2.LINE_AA)
        w.write(img)
    w.release()


if __name__ == '__main__':
    main()
