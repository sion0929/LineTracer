#!/usr/bin/env python3
"""Replay real-robot bags before/after deleting the hill algorithm (verification C).

Same frames, same camera model (calib_real_1204.yaml, LF_X_NEAR=0.350), preset overlays from
--preset. One code version per process, selected by PYTHONPATH:
  * before (main 1f80e3e5): PYTHONPATH=experiments/hill_delete_v4/out/main_src/src/line_follower
  * after  (this branch):   PYTHONPATH=src/line_follower
The before tree is an instrumented copy of the same commit: stage.py records node.view_debug
(the chosen x_far and which condition shortened it). No behaviour is changed.

Per frame it records view (furthest valid BEV row), slope state, mask sha256, fragment count
(components >= 16 cells), IMU/body pitch, rock, and, for the after code, one node per
camera_pitch_source mode (imu / rest / lowpass) on the same frames.

Run with `python`, the experiment environment that has rosbags and cv2 installed.

    PYTHONPATH=src/line_follower python \
      experiments/hill_delete_v4/replay_hill_delete.py --label after --bags v4_20261204T221725 \
      --preset src/line_follower/config/real_board_a.yaml --pitch-modes imu rest lowpass \
      --out experiments/hill_delete_v4/out/after.json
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

# name -> (bag root, use windows relative to the bag start [s])
BAGS = {
    # 4_v4_autonomous: START..KILL from BAGS_INDEX.md
    'v4_20261204T221725': ('experiments/hill_delete_v4/in/bags_v4/4_v4_autonomous', [(30.2, 176.2)]),
    'fwd_v4_20261204T222546': ('experiments/hill_delete_v4/in/bags_v4/4_v4_autonomous', [(94.2, 195.2)]),
    'rev_v4_20261204T224028': ('experiments/hill_delete_v4/in/bags_v4/4_v4_autonomous', [(94.6, 172.6)]),
    'fwd_v4_20261204T230704': ('experiments/hill_delete_v4/in/bags_v4/4_v4_autonomous', [(5.2, 65.2)]),
    # old bags: the same short segments the earlier hill_off review used
    '20261204T091531_61cbb0d3': ('experiments/hill_delete_v4/in/bags', [(0.0, 34.0)]),
    '20261204T102336_f3d4fa4d': ('experiments/hill_delete_v4/in/bags', [(0.0, 20.0)]),
    'teleop_20261204T192753': ('experiments/hill_delete_v4/in/bags', [(0.0, 20.0)]),
    'cam_20261204T182612': ('experiments/hill_delete_v4/in/bags', [(0.0, 15.0)]),
}
# This one bag was recorded after odom_zero.py: /odom carries the old driver offset (12.7, 7.3),
# the run itself used the zeroed /lf/odom0.
ODOM_TOPIC = {'fwd_v4_20261204T230704': '/lf/odom0'}
SHORT = {
    'v4_20261204T221725': 'v4_221725', 'fwd_v4_20261204T222546': 'fwd_222546',
    'rev_v4_20261204T224028': 'rev_224028', 'fwd_v4_20261204T230704': 'fwd_230704',
    '20261204T091531_61cbb0d3': 'bag_091531', '20261204T102336_f3d4fa4d': 'bag_102336',
    'teleop_20261204T192753': 'teleop_192753', 'cam_20261204T182612': 'cam_182612',
}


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


def load_params(overrides, presets, pitch=None):
    vals = build_defaults()
    cfg_dir = Path(node_core.__file__).resolve().parents[1] / 'config'
    vals.update(yaml.safe_load(open(cfg_dir / 'robot.yaml', encoding='utf-8'))['follower_node']['ros__parameters'])
    for f in presets:
        vals.update(yaml.safe_load(open(f, encoding='utf-8'))['follower_node']['ros__parameters'])
    vals['use_sim_time'] = False
    vals.update(overrides)
    if pitch is not None:
        vals['camera_pitch_source'] = pitch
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


def replay(bag_dir, windows, every, conds):
    params = {name: load_params(OVERRIDES, PRESETS, None if name == 'default' else name)
              for name in conds}
    nodes = {name: OfflineNode(params[name]) for name in conds}
    state = {name: dict(oi=0, ii=0, rec=[], tape=[], ms=[]) for name in conds}
    with AnyReader([Path(bag_dir)]) as r:
        conns = {c.topic: c for c in r.connections}
        odom_topic = ODOM_TOPIC.get(Path(bag_dir).name, '/odom')
        for t in ('/camera/image_raw', odom_topic, '/imu'):
            if t not in conns:
                raise SystemExit(f'{bag_dir}: missing {t}')
        cam = conns['/camera/image_raw']
        t0 = r.start_time
        t_end = t0 + int((windows[-1][1] + 1.0) * 1e9)
        t_end = min(t_end, r.end_time)
        odom = [(t, r.deserialize(raw, conns[odom_topic].msgtype))
                for _, t, raw in r.messages(connections=[conns[odom_topic]], start=t0, stop=t_end)]
        imu = [(t, r.deserialize(raw, conns['/imu'].msgtype))
               for _, t, raw in r.messages(connections=[conns['/imu']], start=t0, stop=t_end)]
        od_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in odom])
        im_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in imu])
        k = 0
        for _, t, raw in r.messages(connections=[cam], start=t0, stop=t_end):
            t_rel = (t - t0) * 1e-9
            keep = (k % every == 0) and in_use(t_rel, windows)
            k += 1
            if not keep:
                continue
            msg = r.deserialize(raw, cam.msgtype)
            ct = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            for name in conds:
                node = nodes[name]
                s = state[name]
                while s['oi'] < len(odom) and od_t[s['oi']] <= ct:
                    node.on_odom(odom[s['oi']][1])
                    s['oi'] += 1
                while s['ii'] < len(imu) and im_t[s['ii']] <= ct:
                    node.on_imu(imu[s['ii']][1])
                    s['ii'] += 1
                tic = time.perf_counter()
                ok = node.stage.process(msg)
                s['ms'].append((time.perf_counter() - tic) * 1e3)
                if not ok:
                    continue
                obs = node.last_observation
                m = ((obs.line > 0) & (obs.valid > 0)).astype(np.uint8)
                n_c, _, st_c, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
                body = node.body_pitch_at(ct)
                dbg = getattr(node, 'view_debug', None)
                s['rec'].append(dict(
                    t=round(ct - t0 * 1e-9, 3), state=node.slope_state,
                    elev=float(getattr(node, 'elev', 0.0)), body=float(body * DEG),
                    pitch=float(obs.pitch * DEG), view=round(view_max(obs.valid), 4),
                    rock=float(getattr(node, 'rock', 0.0)), rocking=bool(node.rocking),
                    mask=hashlib.sha256(np.packbits(obs.line > 0).tobytes()).hexdigest()[:16],
                    frags=int((st_c[1:, cv2.CC_STAT_AREA] >= 16).sum()),
                    xfar=(None if dbg is None else dbg.get('x_far')),
                    reasons=(None if dbg is None else list(dbg.get('reasons', [])))))
                s['tape'] += tape_runs(obs.line)
    results = {}
    for name in conds:
        node = nodes[name]
        s = state[name]
        rec = s['rec']
        n = len(rec)
        st = {k: sum(1 for x in rec if x['state'] == k) for k in ('flat', 'climb', 'deck', 'descent')}
        x_flat = min(vision.X_FAR, float(params[name].get('x_far_flat', vision.X_FAR)))
        shrink = [x for x in rec if x['view'] < x_flat - 0.06]
        tape_cm = [w * vision.RES * 100.0 for w in s['tape']]
        results[name] = dict(
            frames=n, states=st, hill_active=sum(1 for x in rec if x['state'] != 'flat'),
            x_flat=x_flat,
            view_shrink=len(shrink), view_shrink_frac=len(shrink) / n if n else 0.0,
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
            frame_frags_mean=float(np.mean([x['frags'] for x in rec])) if rec else None,
            ms_mean=float(np.mean(s['ms'])) if s['ms'] else None,
            ms_p95=float(np.percentile(s['ms'], 95)) if s['ms'] else None,
            frames_rec=rec,
        )
    return results


OVERRIDES = {}
PRESETS = []


def main():
    global OVERRIDES, PRESETS
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--every', type=int, default=2)
    ap.add_argument('--bags', nargs='*', default=list(BAGS))
    ap.add_argument('--override', default='{}', help='JSON dict of parameter overrides')
    ap.add_argument('--preset', nargs='*', default=[], help='overlay yaml files (follower_node section)')
    ap.add_argument('--pitch-modes', nargs='*', default=['default'],
                    help='camera_pitch_source modes; "default" keeps robot.yaml')
    a = ap.parse_args()
    OVERRIDES = json.loads(a.override)
    PRESETS[:] = a.preset
    out = {}
    for name in a.bags:
        root, windows = BAGS[name]
        bag_dir = ROOT / root / name
        tic = time.perf_counter()
        res = replay(bag_dir, windows, a.every, a.pitch_modes)
        out[name] = res
        print(name, f'{time.perf_counter() - tic:.1f}s', json.dumps(
            {cond: {k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()
                    if k != 'frames_rec'} for cond, r in res.items()}, ensure_ascii=False))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps({'label': a.label, 'overrides': OVERRIDES,
                                       'presets': a.preset, 'bags': out}, ensure_ascii=False))
    print('wrote', a.out)


if __name__ == '__main__':
    main()
