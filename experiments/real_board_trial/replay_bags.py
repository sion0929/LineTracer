#!/usr/bin/env python3
"""Replay the real-robot bags over the `use` windows of segments.yaml (real-board trial PR check).

Adapted from the hill-removal review replay. Adds: preset overlays (--preset, the files a robot
launch passes as extra_params), a hash of every frame's line mask and of the final map (to show
the default run is identical to main), and per-frame fragment counts (components >= 16 cells).

Runs with whatever `line_follower` package is first on PYTHONPATH, one condition per process:
  * main e8e51267:  PYTHONPATH=experiments/real_board_trial/out/main_src/src/line_follower:experiments
  * this branch:    PYTHONPATH=src/line_follower:experiments

    PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/replay_bags.py \
      --label a --preset src/line_follower/config/real_board_a.yaml --out experiments/real_board_trial/out/a.json
"""
import argparse
import hashlib
import json
import math
import os
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
os.environ.setdefault('LF_CAMERA_CALIB', str(ROOT / 'src/line_follower/config/calib_real_1204.yaml'))
os.environ.setdefault('LF_X_NEAR', '0.350')

import numpy as np  # noqa: E402
import cv2  # noqa: E402
import yaml  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402

from line_follower import vision  # noqa: E402
import line_follower.node_core as node_core  # noqa: E402
from line_follower.node_core import PoseEstimator  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402
from line_follower.perception.stage import PerceptionStage  # noqa: E402

DEG = 180.0 / math.pi
BAGS = ['20261204T091531_61cbb0d3', '20261204T102336_f3d4fa4d',
        'teleop_20261204T192753', 'cam_20261204T182612']


class _Logger:
    def info(self, *a, **k):
        pass

    def warning(self, *a, **k):
        pass


def build_defaults():
    node_core.ParameterDescriptor = lambda *a, **k: None
    node_core.FloatingPointRange = lambda *a, **k: None

    class _Decl:
        def __init__(self):
            self.values = {}

        def declare_parameter(self, name, default=None, *a):
            self.values[name] = default

    d = _Decl()
    node_core.declare_follower_parameters(d)
    return d.values


PRESETS = []


def load_params(overrides):
    vals = build_defaults()
    cfg_dir = Path(node_core.__file__).resolve().parents[1] / 'config'
    cfg = yaml.safe_load(open(cfg_dir / 'robot.yaml', encoding='utf-8'))
    vals.update(cfg['follower_node']['ros__parameters'])
    for f in PRESETS:      # later files win, like robot.launch extra_params
        vals.update(yaml.safe_load(open(f, encoding='utf-8'))['follower_node']['ros__parameters'])
    vals['use_sim_time'] = False
    vals.update(overrides)
    return vals


class OfflineNode(PoseEstimator):
    def __init__(self, values):
        self.values = dict(values)
        self.map = PerceptionStage.make_map(self)
        self.init_pose_state()
        self.done = False
        self.slope_state = 'flat'
        self.last_obstacle = None
        self.last_observation = None
        self.obstacles = []
        self.restorer = None
        self.far_stats = [0, 0]
        self.perception = make_perception(self.values.get('perception', 'rule'), self)
        self.stage = PerceptionStage(self)

    def has_parameter(self, k):
        return k in self.values

    def get_parameter(self, k):
        return SimpleNamespace(value=self.values[k])

    def get_name(self):
        return 'follower_node'

    def get_logger(self):
        return _Logger()


def tape_runs(line, x0=0.36, x1=0.65):
    r0 = int((vision.X_FAR - x1) / vision.RES)
    r1 = int((vision.X_FAR - x0) / vision.RES)
    out = []
    for row in line[max(r0, 0):max(r1, 0)] > 0:
        d = np.diff(np.r_[0, row.astype(np.int8), 0])
        s = np.nonzero(d == 1)[0]
        e = np.nonzero(d == -1)[0]
        out += [int(b - a) for a, b in zip(s, e) if 2 <= b - a <= 16]
    return out


def map_metrics(grid):
    binary = (grid > 0).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    widths = []
    if n > 1:
        dist = cv2.distanceTransform(binary, cv2.DIST_L2, 5)
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area >= 20:
                widths.append(float(2.0 * dist[lab == i].max() * vision.RES * 100.0))
    isolated = int(sum(1 for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] <= 8))
    return dict(cells=int(binary.sum()), components=int(max(0, n - 1)), isolated=isolated,
                width_cm=float(np.median(widths)) if widths else None, n_width=int(len(widths)))


def view_max(valid):
    rows = np.flatnonzero(valid.any(axis=1))
    return float(vision.X_FAR - rows[0] * vision.RES) if len(rows) else 0.0


def in_use(t, windows):
    return any(a <= t <= b for a, b in windows)


def replay(bag_dir, windows, every):
    node = OfflineNode(load_params(OVERRIDES))
    odom, imu = [], []
    with AnyReader([Path(bag_dir)]) as r:
        conns = {c.topic: c for c in r.connections}
        for t in ('/camera/image_raw', '/odom', '/imu'):
            if t not in conns:
                raise SystemExit(f'{bag_dir}: missing {t}')
        cam = conns['/camera/image_raw']
        t0 = r.start_time
        odom = [(t, r.deserialize(raw, conns['/odom'].msgtype))
                for _, t, raw in r.messages(connections=[conns['/odom']], start=t0, stop=r.end_time)]
        imu = [(t, r.deserialize(raw, conns['/imu'].msgtype))
               for _, t, raw in r.messages(connections=[conns['/imu']], start=t0, stop=r.end_time)]
        od_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in odom])
        im_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in imu])
        oi = ii = k = 0
        rec, tape, ms, frags = [], [], [], []
        hmask = hashlib.sha256()
        for _, t, raw in r.messages(connections=[cam], start=t0, stop=r.end_time):
            t_rel = (t - t0) * 1e-9
            keep = (k % every == 0) and in_use(t_rel, windows)
            k += 1
            if not keep:
                continue
            msg = r.deserialize(raw, cam.msgtype)
            ct = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            while oi < len(odom) and od_t[oi] <= ct:
                node.on_odom(odom[oi][1])
                oi += 1
            while ii < len(imu) and im_t[ii] <= ct:
                node.on_imu(imu[ii][1])
                ii += 1
            tic = time.perf_counter()
            ok = node.stage.process(msg)
            ms.append((time.perf_counter() - tic) * 1e3)
            if not ok:
                continue
            obs = node.last_observation
            m = ((obs.line > 0) & (obs.valid > 0)).astype(np.uint8)
            hmask.update(np.packbits(obs.line > 0).tobytes())
            n_c, _, st_c, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
            frags.append(int((st_c[1:, cv2.CC_STAT_AREA] >= 16).sum()))
            body = node.body_pitch_at(ct)
            rec.append(dict(t=round(ct - t0 * 1e-9, 3), state=node.slope_state,
                            elev=float(getattr(node, 'elev', 0.0)), body=float(body * DEG),
                            pitch=float(obs.pitch * DEG), view=round(view_max(obs.valid), 4),
                            rock=float(getattr(node, 'rock', 0.0)),
                            rocking=bool(node.rocking)))
            tape += tape_runs(obs.line)
    n = len(rec)
    st = {s: sum(1 for x in rec if x['state'] == s) for s in ('flat', 'climb', 'deck', 'descent')}
    active = sum(1 for x in rec if x['state'] != 'flat')
    shrink = sum(1 for x in rec if x['view'] < vision.X_FAR - 0.06)
    tape_cm = [w * vision.RES * 100.0 for w in tape]
    return dict(
        frames=n, states=st, hill_active=active,
        hill_active_frac=active / n if n else 0.0,
        view_shrink=shrink, view_shrink_frac=shrink / n if n else 0.0,
        view_median=float(np.median([x['view'] for x in rec])) if n else None,
        view_p05=float(np.percentile([x['view'] for x in rec], 5)) if n else None,
        max_abs_pitch=float(max((abs(x['body']) for x in rec), default=0.0)),
        max_rock=float(max((x['rock'] for x in rec), default=0.0)),
        rocking_frames=sum(1 for x in rec if x['rocking']),
        max_elev=float(max((x['elev'] for x in rec), default=0.0)),
        tape_n=len(tape_cm),
        tape_median_cm=float(np.median(tape_cm)) if tape_cm else None,
        tape_p25_cm=float(np.percentile(tape_cm, 25)) if tape_cm else None,
        tape_p75_cm=float(np.percentile(tape_cm, 75)) if tape_cm else None,
        map=map_metrics(node.map.grid),
        map_sha=hashlib.sha256(np.ascontiguousarray(node.map.grid).tobytes()).hexdigest()[:16],
        mask_sha=hmask.hexdigest()[:16],
        frame_frags_mean=float(np.mean(frags)) if frags else None,
        ms_mean=float(np.mean(ms)) if ms else None,
        ms_p95=float(np.percentile(ms, 95)) if ms else None,
        frames_rec=rec,
    )


OVERRIDES = {}


def main():
    global OVERRIDES
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--every', type=int, default=3)
    ap.add_argument('--bags', nargs='*', default=BAGS)
    ap.add_argument('--override', default='{}', help='JSON dict of parameter overrides')
    ap.add_argument('--preset', nargs='*', default=[], help='overlay yaml files (follower_node section)')
    a = ap.parse_args()
    OVERRIDES = json.loads(a.override)
    PRESETS[:] = a.preset
    seg = yaml.safe_load(open(ROOT / 'experiments/real_board_trial/in/segments.yaml', encoding='utf-8'))
    out = {}
    for name in a.bags:
        bag_dir = ROOT / 'experiments/real_board_trial/in/bags' / name
        windows = seg['bags'][name]['use']
        tic = time.perf_counter()
        res = replay(bag_dir, windows, a.every)
        out[name] = res
        print(name, f'{time.perf_counter() - tic:.1f}s', json.dumps(
            {k: (round(v, 3) if isinstance(v, float) else v) for k, v in res.items()
             if k != 'frames_rec'}, ensure_ascii=False))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps({'label': a.label, 'overrides': OVERRIDES, 'bags': out},
                                      ensure_ascii=False))
    print('wrote', a.out)


if __name__ == '__main__':
    main()
