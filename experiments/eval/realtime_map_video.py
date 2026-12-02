#!/usr/bin/env python3
"""Real-time video of Isaac runs: camera | raw_map | path_map, updated frame by frame.

- raw map: the perception map (LineMap with the run's map settings) rebuilt from the run's own
  perception log; the camera footprint written this frame (blue tint), the line it saw (green).
- path_map: the WHOLE raw map refined at every frame (path_map.py: specks dropped, thinned to the
  centre line, line ends <= 12 cm apart and pointing at each other bridged; bridges in magenta),
  so a line enters the path_map the frame it is perceived, however far ahead. The planner's
  current path (planning.rule.RulePlanner re-run read-only on the raw map with the run's
  parameters, since paths are not logged) is drawn thin for reference.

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
from line_follower import path_map as PM  # noqa: E402

ORANGE, BLUE, INK, TINT, GREEN = (52, 104, 235), (214, 120, 42), (11, 11, 11), (250, 225, 190), (60, 170, 40)
PATHNOW, BRIDGE = (30, 140, 20), (200, 40, 200)
W, H, P = 1920, 720, 620
SLOPE = ['flat', 'climb', 'deck', 'descent']
MAP_KEYS = ('map_mode', 'map_l_hit', 'map_l_miss', 'map_l_min', 'map_l_max', 'map_l_thresh', 'map_near_priority',
            'map_near_margin', 'map_near_erase', 'map_far_confirm', 'map_far_conf', 'map_miss_confirm',
            'map_edge_guard', 'map_far_miss_keep', 'map_hill_elev', 'map_path_map', 'map_planning_layer')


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
        m = self.res.get('map')
        if not m or m == 'official' or not str(m).endswith('.json'):
            self.route = np.load(ROOT / 'experiments/gt.npy')[:, :2]
            self.rp = route_points(self.route)
            self.bounds = [0, 0, 3.3, 3.3]
        else:
            meta = json.loads(Path(m).read_text())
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
        self.trail, self.cur, self.cam = [], None, None
        rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
        self.xr, self.yr = vision.bev_to_robot(cols + 0.5, rows + 0.5)
        self.end_t = float(np.load(Path(run) / 'trajectory.npy')[-1, 0])
        self.mapped = 0.0
        self.dirty, self.pm = False, None
        self.full, self.full_end, self.n_full = [], 'open', 0
        self.n_bridge = 0
        n = len(self.rp)
        self.seen_rp = np.zeros(n, bool)          # route point inside some frame's written view so far
        self.raw_ok = np.zeros(n, bool)           # route point with a raw_map cell within 1.5 cm now
        self.path_ok = np.zeros(n, bool)          # ... with a path_map cell within 1.5 cm now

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
                            self.d['pose'][i], slope=int(self.d['slope'][i]), elev=float(self.d['elev'][i]))
            n = self.node
            n.pose, n.travel = tuple(self.d['pose'][i]), float(self.d['travel'][i])
            n.slope_state = SLOPE[max(0, int(self.d['slope'][i]))]
            self.planner.replan()
            self.trail.append(self.d['pose'][i])
            self.mark_seen(i)
            self.cur = i
            self.k += 1
            self.dirty = True

    def mark_seen(self, i):
        x, y, th = self.d['pose'][i]
        c, s = math.cos(th), math.sin(th)
        dx, dy = self.rp[:, 0] - x, self.rp[:, 1] - y
        xr, yr = c * dx + s * dy, -s * dx + c * dy
        row = np.round((vision.X_FAR - xr) / vision.RES).astype(int)
        col = np.round((vision.Y_HALF - yr) / vision.RES).astype(int)
        ok = (row >= 0) & (row < vision.BH) & (col >= 0) & (col < vision.BW)
        hit = np.zeros(len(self.rp), bool)
        hit[ok] = self.d['valid'][i][row[ok], col[ok]]
        self.seen_rp |= hit

    def base(self, ok):
        """Real line coloured by state: grey never in view, red in view but not in this map, pale in it."""
        pan = np.full((P, P, 3), 252, np.uint8)
        for state, col, r in ((~self.seen_rp, (200, 200, 200), 2), (self.seen_rp & ok, (200, 215, 245), 2),
                              (self.seen_rp & ~ok, (40, 40, 225), 4)):
            for q in self.rp[state][::2]:
                cv2.circle(pan, self.px(*q), r, col, -1)
        return pan

    def cells_ok(self, layer):
        x0, y0 = self.bounds[0], self.bounds[1]
        if not layer.any():
            return np.zeros(len(self.rp), bool)
        ii, jj = np.nonzero(layer)
        cells = np.column_stack(((jj + 0.5) * RES + x0, (ii + 0.5) * RES + y0))
        return cKDTree(cells).query(self.rp)[0] <= 0.015

    def camera(self):
        """Camera frame with the area written this frame (blue), its far limit (yellow) and the line
        cells it found (green), projected back with the frame's pitch on a level plane."""
        cam = cv2.resize(self.cam, (640, 480)) if self.cam is not None else np.zeros((480, 640, 3), np.uint8)
        if self.cur is None:
            return cam, None
        valid, line = self.d['valid'][self.cur], self.d['line'][self.cur]
        if not valid.any():
            return cam, None
        th = float(self.d['pitch'][self.cur]) if np.isfinite(self.d['pitch'][self.cur]) else math.radians(0.33)
        u, v = vision.ground_to_image(self.xr, self.yr, th)
        sel = valid[::3, ::3]
        pts = np.column_stack((u[::3, ::3][sel], v[::3, ::3][sel])).astype(np.int32)
        over = cam.copy()
        if len(pts) >= 3:
            cv2.fillPoly(over, [cv2.convexHull(pts)], (235, 170, 80))
            cam = cv2.addWeighted(over, 0.3, cam, 0.7, 0)
        rows = np.argmax(valid, axis=0)                       # farthest valid row per column
        cols = np.nonzero(valid.any(axis=0))[0]
        far = np.column_stack((u[rows[cols], cols], v[rows[cols], cols])).astype(np.int32)
        cv2.polylines(cam, [far], False, (0, 215, 255), 2, cv2.LINE_AA)
        xfar = float(self.xr[valid].max())
        m = line & valid
        for a, b in zip(u[m][::3], v[m][::3]):
            if 0 <= a < 640 and 0 <= b < 480:
                cv2.circle(cam, (int(a), int(b)), 3, (60, 220, 40), -1)
        return cam, xfar

    def robot(self, pan):
        if self.trail:
            x, y, th = self.trail[-1]
            a = self.px(x, y)
            cv2.circle(pan, a, 7, BLUE, -1, cv2.LINE_AA)
            cv2.arrowedLine(pan, a, self.px(x + 0.12 * math.cos(th), y + 0.12 * math.sin(th)), BLUE, 2,
                            cv2.LINE_AA, tipLength=0.35)

    def raw_panel(self, k):
        x0, y0, x1, y1 = self.bounds
        if k % 5 == 0:
            self.raw_ok = self.cells_ok(self.window())
        pan = self.base(self.raw_ok)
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
        self.robot(pan)
        return pan

    def window(self):
        x0, y0, x1, y1 = self.bounds
        n = int(round((x1 - x0) / RES))
        return self.map.grid[C0 + int(round(y0 / RES)):C0 + int(round(y0 / RES)) + n,
                             C0 + int(round(x0 / RES)):C0 + int(round(x0 / RES)) + n] > 0

    def path_panel(self):
        if self.dirty or self.pm is None:
            if self.map.path is not None:
                # the node's own path layer (map_path_map: true), exactly what planning read
                x0, y0, x1, y1 = self.bounds
                n = int(round((x1 - x0) / RES))
                w = np.s_[C0 + int(round(y0 / RES)):C0 + int(round(y0 / RES)) + n,
                          C0 + int(round(x0 / RES)):C0 + int(round(x0 / RES)) + n]
                bridges = self.map.path_state[w] == 3
                centre = (self.map.path[w] > 0) & ~bridges
            else:
                pm = PM.build(self.window())
                centre, bridges = pm.line & ~pm.bridges, pm.bridges
            k = np.ones((3, 3), np.uint8)
            self.pm = (cv2.dilate(centre.astype(np.uint8), k), cv2.dilate(bridges.astype(np.uint8), k))
            self.n_bridge = int(cv2.connectedComponents(bridges.astype(np.uint8))[0] - 1)
            self.path_ok = self.cells_ok(centre | bridges)
            self.dirty = False
        pan = self.base(self.path_ok)
        for layer, col in ((self.pm[0], INK), (self.pm[1], BRIDGE)):
            big = cv2.resize(np.flipud(layer), (P, P), interpolation=cv2.INTER_AREA) > 0
            pan[big] = col
        # the whole path ahead: from the robot along the map as far as it is connected (the map's own
        # trace, reading the path layer when map_planning_layer is 'path'), rebuilt every 5 frames
        self.n_full += 1
        if self.trail and self.n_full % 5 == 1:
            x, y, th = self.trail[-1]
            start = self.map.snap(x, y, 0.06) or (x, y)
            pts, self.full_end = self.map.trace(start[0], start[1], th, length=20.0, step=0.02)
            self.full = pts
        if len(self.full) >= 2:
            cv2.polylines(pan, [np.array([self.px(*q) for q in self.full], np.int32)], False, (170, 150, 0), 5,
                          cv2.LINE_AA)
            col = (0, 140, 255) if self.full_end == 'open' else (40, 160, 40)
            cv2.circle(pan, self.px(*self.full[-1]), 9, col, -1, cv2.LINE_AA)
        p = self.node.path
        if len(p) >= 2:
            cv2.polylines(pan, [np.array([self.px(*q) for q in p], np.int32)], False, PATHNOW, 2, cv2.LINE_AA)
        self.robot(pan)
        return pan

    def full_length(self):
        f = np.asarray(self.full) if len(self.full) >= 2 else None
        return float(np.hypot(*np.diff(f, axis=0).T).sum()) if f is not None else 0.0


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
            cam, xfar = r.camera()
            img[60:540, 20:660] = cam
            img[80:80 + P, 670:670 + P] = r.raw_panel(k)
            img[80:80 + P, 1290:1290 + P] = r.path_panel()
            title(img, f'{r.name}   {a.label}   t = {t:4.1f} s   travel {r.node.travel:4.1f} m', 20, 38, 0.85)
            title(img, 'camera: blue = area processed now, yellow = its far limit' +
                  (f' ({xfar:.2f} m ahead)' if xfar else '') + ', green = line found', 20, 565, 0.5, (60, 60, 60), 1)
            seen = r.seen_rp
            miss_raw = int((seen & ~r.raw_ok).sum())
            miss_path = int((seen & ~r.path_ok).sum())
            title(img, f'raw_map   missed {miss_raw} cm   not yet in view {int((~seen).sum())} cm', 670, 72, 0.6)
            title(img, f'path_map  missed {miss_path} cm  bridges {r.n_bridge}  path ahead {r.full_length():.1f} m'
                  + (' (map ends)' if r.full_end == 'open' else f' ({r.full_end})'), 1290, 72, 0.5)
            legend = ['real line: grey = never in view yet, RED = in view but not in the map (missed),',
                      '           pale = in the map',
                      'raw_map: black = perceived cells, green = found this frame, light blue = written now',
                      'path_map: black = refined line, magenta = bridged gap, teal = whole path ahead (to where',
                      '          the map ends: orange dot), thin green = planner path now',
                      'blue: robot   (camera overlay: level-plane projection, approximate on the ramp)']
            for j, s in enumerate(legend):
                title(img, s, 20, 595 + 18 * j, 0.45, (60, 60, 60), 1)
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
