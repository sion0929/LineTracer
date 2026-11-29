#!/usr/bin/env python3
"""Real-time video of Isaac runs: camera | raw perception map | path map, updated frame by frame.

- raw map: the perception map (LineMap with the run's map settings) rebuilt from the run's own
  perception log; the camera footprint written this frame (blue tint), the line it saw (green).
- path map: the planning output. Planning paths are not logged, so the same planner
  (planning.rule.RulePlanner, read-only, the run's parameters: rule.yaml + overlay) is re-run on
  that map at every logged frame; every path it produced is kept (thin), the current one is bold.

    PYTHONPATH=src/line_follower python3 experiments/eval/realtime_map_video.py OUT.mp4 RUN [RUN ...] \
        [--overlay experiments/isaac/params/crest_guard.yaml] [--label "V8 + crest_guard"]
"""
import argparse
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
from line_follower import node_core, vision  # noqa: E402
from line_follower.control import make_controller  # noqa: E402
from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.perception.log import load  # noqa: E402
from line_follower.planning.rule import RulePlanner  # noqa: E402

ORANGE, BLUE, INK, TINT, GREEN = (52, 104, 235), (214, 120, 42), (11, 11, 11), (250, 225, 190), (60, 170, 40)
PATHC, PATHNOW = (120, 150, 110), (30, 140, 20)
W, H, P = 1920, 720, 620
SLOPE = ['flat', 'climb', 'deck', 'descent']
MAP_KEYS = ('map_mode', 'map_l_hit', 'map_l_miss', 'map_l_min', 'map_l_max', 'map_l_thresh', 'map_near_priority',
            'map_near_margin', 'map_near_erase', 'map_far_confirm', 'map_far_conf', 'map_miss_confirm',
            'map_edge_guard', 'map_far_miss_keep')


def follower_params(overlay):
    rec = SimpleNamespace(p={})
    rec.declare_parameter = lambda name, default=None, *a, **k: rec.p.__setitem__(name, default)
    node_core.rng = lambda *a, **k: None                     # no rcl_interfaces off the robot
    node_core.ParameterDescriptor = lambda *a, **k: None
    node_core.declare_follower_parameters(rec)
    for f in [ROOT / 'src/line_follower/config/rule.yaml'] + ([Path(overlay)] if overlay else []):
        y = yaml.safe_load(f.read_text())
        sec = y.get('follower_node') or y.get('/**') or {}
        rec.p.update(sec.get('ros__parameters', {}))
    return rec.p


class PlanNode(Frames):
    """What RulePlanner reads on follower_node / planning_node."""

    def __init__(self, line_map, params):
        self.params = params
        self.map = line_map
        self.pose, self.travel = None, 0.0
        self.path, self.path_end, self.t_point = [], 'open', None
        self.restorer, self.last_observation = None, None
        self.pitch_f, self.rocking, self.slope_state, self.done = 0.0, False, 'flat', False
        self.controller = make_controller(params.get('controller', 'rule'), self)

    def get_parameter(self, n):
        return SimpleNamespace(value=self.params[n])

    def has_parameter(self, n):
        return n in self.params

    def get_logger(self):
        return SimpleNamespace(info=lambda *_: None, warning=lambda *_: None)


def route_points(route, step=0.01):
    seg = np.hypot(*np.diff(route, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    f = np.arange(0, s[-1], step)
    return np.column_stack([np.interp(f, s, route[:, 0]), np.interp(f, s, route[:, 1])])


class Run:
    def __init__(self, run, params):
        self.name = Path(run).name
        self.res = json.loads((Path(run) / 'result.json').read_text())
        meta = json.loads(Path(self.res['map']).read_text())
        self.route = np.asarray(meta['centerline'])[:, :2]
        self.rp = route_points(self.route)
        self.bounds = meta.get('mat_bounds', [0, 0, 3.3, 3.3])
        self.cap = cv2.VideoCapture(str(Path(run) / 'camera.mp4'))
        self.fps = self.cap.get(cv2.CAP_PROP_FPS) or 30.0
        _, self.d = load(Path(run) / 'perception_log')
        self.idx = list(np.nonzero(self.d['used'])[0])
        self.k = 0
        self.map = LineMap(**{k: params[k] for k in MAP_KEYS})
        self.node = PlanNode(self.map, params)
        self.planner = RulePlanner(self.node)
        self.paths = np.full((P, P), False)
        self.trail, self.cur, self.cam = [], None, None
        rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
        self.xr, self.yr = vision.bev_to_robot(cols + 0.5, rows + 0.5)
        self.end_t = float(np.load(Path(run) / 'trajectory.npy')[-1, 0])
        self.mapped = 0.0

    def px(self, x, y):
        x0, y0, x1, y1 = self.bounds
        s = P / max(x1 - x0, y1 - y0)
        return int((x - x0) * s), int(P - (y - y0) * s)

    def step(self, t):
        ok, cam = self.cap.read()
        if ok:
            self.cam = cam
        while self.k < len(self.idx) and self.d['t'][self.idx[self.k]] <= t:
            i = self.idx[self.k]
            self.map.update((self.d['line'][i] * 255).astype(np.uint8), (self.d['valid'][i] * 255).astype(np.uint8),
                            self.d['pose'][i])
            n = self.node
            n.pose, n.travel = tuple(self.d['pose'][i]), float(self.d['travel'][i])
            n.slope_state = SLOPE[max(0, int(self.d['slope'][i]))]
            self.planner.replan()
            if len(n.path) >= 2:
                cv2.polylines(img := np.zeros((P, P), np.uint8), [np.array([self.px(*p) for p in n.path], np.int32)],
                              False, 1, 1)
                self.paths |= img > 0
            self.trail.append(self.d['pose'][i])
            self.cur = i
            self.k += 1

    def base(self):
        pan = np.full((P, P, 3), 252, np.uint8)
        cv2.polylines(pan, [np.array([self.px(*p) for p in self.route], np.int32)], False, (200, 215, 245), 3,
                      cv2.LINE_AA)
        return pan

    def robot(self, pan):
        if self.trail:
            x, y, th = self.trail[-1]
            a = self.px(x, y)
            cv2.circle(pan, a, 7, BLUE, -1, cv2.LINE_AA)
            cv2.arrowedLine(pan, a, self.px(x + 0.12 * math.cos(th), y + 0.12 * math.sin(th)), BLUE, 2,
                            cv2.LINE_AA, tipLength=0.35)

    def raw_panel(self, k):
        x0, y0, x1, y1 = self.bounds
        pan = self.base()
        s = P / (x1 - x0)
        if self.cur is not None:
            valid, line = self.d['valid'][self.cur], self.d['line'][self.cur]
            px, py, th = self.d['pose'][self.cur]
            c, sn = math.cos(th), math.sin(th)
            u = ((px + c * self.xr - sn * self.yr - x0) * s).astype(int)
            v = (P - (py + sn * self.xr + c * self.yr - y0) * s).astype(int)
            ok = (u >= 0) & (u < P) & (v >= 0) & (v < P)
            pan[v[valid & ok], u[valid & ok]] = TINT
        n = int(round((x1 - x0) / RES))
        g = self.map.grid[C0 + int(round(y0 / RES)):C0 + int(round(y0 / RES)) + n,
                          C0 + int(round(x0 / RES)):C0 + int(round(x0 / RES)) + n] > 0
        pan[cv2.resize(np.flipud(g.astype(np.uint8)), (P, P), interpolation=cv2.INTER_NEAREST) > 0] = INK
        if self.cur is not None:
            m = line & ok
            pan[v[m], u[m]] = GREEN
        if k % 15 == 0 and g.any():
            ii, jj = np.nonzero(g)
            cells = np.column_stack(((jj + 0.5) * RES + x0, (ii + 0.5) * RES + y0))
            self.mapped = float((cKDTree(cells).query(self.rp)[0] <= 0.015).mean())
        self.robot(pan)
        return pan

    def path_panel(self):
        pan = self.base()
        pan[self.paths] = PATHC
        p = self.node.path
        if len(p) >= 2:
            cv2.polylines(pan, [np.array([self.px(*q) for q in p], np.int32)], False, PATHNOW, 4, cv2.LINE_AA)
        self.robot(pan)
        return pan


def title(img, txt, x, y, scale=0.7, col=INK, th=2):
    cv2.putText(img, txt, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--overlay', default=str(ROOT / 'experiments/isaac/params/crest_guard.yaml'))
    ap.add_argument('--label', default='V8 + crest_guard')
    ap.add_argument('--tail', type=float, default=2.0)
    a = ap.parse_args()
    params = follower_params(a.overlay)
    w = None
    for run in a.runs:
        r = Run(run, params)
        if w is None:
            w = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*'mp4v'), r.fps, (W, H))
        for k in range(int((r.end_t + a.tail) * r.fps)):
            t = k / r.fps
            r.step(t)
            img = np.full((H, W, 3), 238, np.uint8)
            if r.cam is not None:
                img[60:540, 20:660] = cv2.resize(r.cam, (640, 480))
            img[80:80 + P, 670:670 + P] = r.raw_panel(k)
            img[80:80 + P, 1290:1290 + P] = r.path_panel()
            title(img, f'{r.name}   {a.label}   t = {t:4.1f} s   travel {r.node.travel:4.1f} m', 20, 38, 0.85)
            title(img, 'camera', 20, 565, 0.6, (80, 80, 80), 1)
            title(img, f'raw map (perception)   route in map {100 * r.mapped:3.0f} %', 670, 72, 0.65)
            title(img, 'path map (planning: all paths, current bold)', 1290, 72, 0.65)
            legend = ['black: perception map', 'green: line seen this frame', 'light blue: view written this frame',
                      'pale orange: real line', 'blue: robot', 'grey-green: planned paths so far',
                      'dark green: current planned path']
            for j, s in enumerate(legend):
                title(img, s, 20, 600 + 17 * j, 0.5, (60, 60, 60), 1)
            if t > r.end_t:
                ok = r.res['reason'] == 'finished'
                msg = 'FINISHED' if ok else f"STOPPED: {r.res['reason'][:40]}"
                cv2.rectangle(img, (20, 500), (660, 540), (40, 140, 40) if ok else (40, 40, 220), -1)
                title(img, msg, 30, 530, 0.85, (255, 255, 255))
            w.write(img)
        print(r.name, r.res['reason'], flush=True)
    w.release()


if __name__ == '__main__':
    sys.exit(main())
