#!/usr/bin/env python3
"""Offline hill_off discrimination on real-robot bags (3 conditions, same frames).

Reads the read-only bags under experiments/hill_off/in/bags (never writes them), feeds
/odom + /imu into the real PoseEstimator, and runs the real PerceptionStage on camera frames
sampled at a few Hz. Conditions:
    기본            hill_off=False (the current robot.yaml defaults)
    hill_off+IMU    hill_off=True, hill_off_imu_proj=True  (keep IMU projection correction)
    hill_off noIMU  hill_off=True, hill_off_imu_proj=False (fixed mount pitch)

Reports, per bag and condition: hill-active frame fraction by state, view shrink, line BEV
width (true 2 cm), final map line cells / isolated components / line width, processing time.
Writes figures (Korean labels) and a small JSON summary under experiments/hill_off/out.

    PYTHONPATH=src/line_follower:experiments \
      taskset -c 0-7 nice -n 10 <lf_b_dl python> experiments/hill_off/replay_bags.py
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
os.environ.setdefault('LF_CAMERA_CALIB', 'experiments/hill_off/in/calib_c.yaml')
os.environ.setdefault('LF_X_NEAR', '0.350')

import numpy as np  # noqa: E402
import cv2  # noqa: E402
import yaml  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402

from line_follower import vision  # noqa: E402
import line_follower.node_core as node_core  # noqa: E402
from line_follower.node_core import PoseEstimator  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402
from line_follower.perception.stage import PerceptionStage  # noqa: E402

FONT_PATH = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
if Path(FONT_PATH).is_file():
    matplotlib.rcParams['font.family'] = font_manager.FontProperties(fname=FONT_PATH).get_name()
matplotlib.rcParams['axes.unicode_minus'] = False

BAGS = {
    '20261204T091531_61cbb0d3': dict(every=3, max_s=34.0),
    '20261204T102336_f3d4fa4d': dict(every=7, max_s=20.0),
    'cam_20261204T182612': dict(every=7, max_s=15.0),
    'teleop_20261204T192753': dict(every=7, max_s=20.0),
}
CONDS = [('기본', False, True), ('hill_off+IMU', True, True), ('hill_off noIMU', True, False)]
DEG = 180.0 / math.pi


class _Logger:
    def info(self, *a, **k):
        pass

    def warning(self, *a, **k):
        pass


def build_defaults():
    """Every follower_node parameter default, from the real declaration function."""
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


def robot_params(hill_off, imu_proj):
    vals = build_defaults()
    cfg = yaml.safe_load(open(ROOT / 'src/line_follower/config/robot.yaml', encoding='utf-8'))
    vals.update(cfg['follower_node']['ros__parameters'])
    vals['use_sim_time'] = False
    vals['hill_off'] = bool(hill_off)
    vals['hill_off_imu_proj'] = bool(imu_proj)
    return vals


class OfflineNode(PoseEstimator):
    """PoseEstimator + real perception stage on an offline bag (no ROS)."""

    def __init__(self, values):
        self.values = dict(values)
        self.map = PerceptionStage.make_map(self)
        self.init_pose_state()
        self.hill_off = bool(self.values.get('hill_off', False))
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
                width_cm=float(np.median(widths)) if widths else None,
                n_width=int(len(widths)))


def view_max(valid):
    rows = np.flatnonzero(valid.any(axis=1))
    if len(rows) == 0:
        return 0.0
    return float(vision.X_FAR - rows[0] * vision.RES)


def replay(bag_dir, every, max_s, want_scene=True):
    conds = [name for name, _, _ in CONDS]
    nodes = {name: OfflineNode(robot_params(h, i)) for name, h, i in CONDS}
    state = {name: dict(oi=0, ii=0, rec=[], tape=[], ms=[], best=None) for name in conds}
    scene = dict(frame=None, line=None, valid=None, t=None, pitch=0.0, name='기본')
    with AnyReader([Path(bag_dir)]) as r:
        conns = {c.topic: c for c in r.connections}
        need = [t for t in ('/camera/image_raw', '/odom', '/imu') if t in conns]
        if len(need) < 3:
            raise SystemExit(f'{bag_dir}: missing topics {set(["camera","odom","imu"]) - set(need)}')
        cam = conns['/camera/image_raw']
        t0 = r.start_time
        t1 = min(r.end_time, t0 + int(max_s * 1e9))
        odom = [(t, r.deserialize(raw, conns['/odom'].msgtype))
                for _, t, raw in r.messages(connections=[conns['/odom']], start=t0, stop=t1)]
        imu = [(t, r.deserialize(raw, conns['/imu'].msgtype))
               for _, t, raw in r.messages(connections=[conns['/imu']], start=t0, stop=t1)]
        od_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in odom])
        im_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in imu])
        k = 0
        for _, _, raw in r.messages(connections=[cam], start=t0, stop=t1):
            if (k % every) != 0:
                k += 1
                continue
            k += 1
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
                view = view_max(obs.valid)
                body = node.body_pitch_at(ct)
                s['rec'].append(dict(t=ct - t0 / 1e9, state=node.slope_state, elev=float(getattr(node, 'elev', 0.0)),
                                     body=float(body * DEG), pitch=float(obs.pitch * DEG),
                                     view=view, rocking=bool(node.rocking),
                                     rise=getattr(node, 'rise_cut', None), on_deck=bool(getattr(node, 'on_deck', False))))
                s['tape'] += tape_runs(obs.line)
                if name == conds[0] and want_scene:
                    if s['best'] is None or abs(body) > s['best'][0]:
                        bgr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                        if msg.encoding == 'rgb8':
                            bgr = bgr[:, :, ::-1]
                        s['best'] = (abs(body), bgr.copy(), obs.line.copy(), obs.valid.copy(),
                                     float(obs.pitch * DEG), float(body * DEG), ct - t0 / 1e9)
    results = {}
    for name in conds:
        node = nodes[name]
        s = state[name]
        rec = s['rec']
        n = len(rec)
        st = {k: sum(1 for x in rec if x['state'] == k) for k in ('flat', 'climb', 'deck', 'descent')}
        active = sum(1 for x in rec if x['state'] != 'flat')
        shrink = sum(1 for x in rec if x['view'] < vision.X_FAR - 0.06)
        mm = map_metrics(node.map.grid)
        tape_cm = [w * vision.RES * 100.0 for w in s['tape']]
        results[name] = dict(
            frames=n, states=st, hill_active=active,
            hill_active_frac=float(active / n) if n else 0.0,
            view_shrink=shrink, view_shrink_frac=float(shrink / n) if n else 0.0,
            max_view=float(max((x['view'] for x in rec), default=0.0)),
            max_abs_pitch=float(max((abs(x['body']) for x in rec), default=0.0)),
            max_elev=float(max((x['elev'] for x in rec), default=0.0)),
            tape_n=len(tape_cm),
            tape_median_cm=float(np.median(tape_cm)) if tape_cm else None,
            tape_p25_cm=float(np.percentile(tape_cm, 25)) if tape_cm else None,
            tape_p75_cm=float(np.percentile(tape_cm, 75)) if tape_cm else None,
            map=mm,
            ms_mean=float(np.mean(s['ms'])) if s['ms'] else None,
            ms_p95=float(np.percentile(s['ms'], 95)) if s['ms'] else None,
        )
    if state[conds[0]]['best']:
        b = state[conds[0]]['best']
        scene.update(dict(x=b[0], frame=b[1], line=b[2], valid=b[3], pitch=b[4], body=b[5], t=b[6]))
    return results, nodes, state, scene


def small_jpg(png, jpg, max_w=1500, quality=80):
    from PIL import Image
    im = Image.open(png).convert('RGB')
    im.thumbnail((max_w, max_w))
    im.save(jpg, quality=quality, optimize=True)


def draw_bag(name, results, nodes, state, scene, out):
    """Pitch time series + camera/BEV scene + 3 final maps and line widths."""
    rec = state['기본']['rec']
    ts = np.array([x['t'] for x in rec])
    pitch = np.array([x['body'] for x in rec])
    active = np.array([x['state'] != 'flat' for x in rec])
    fig = plt.figure(figsize=(15, 12))
    gs = fig.add_gridspec(3, 3, height_ratios=[1.0, 1.15, 1.0])
    ax = fig.add_subplot(gs[0, :])
    ax.plot(ts, pitch, color='#1f4e79', lw=1.1, label='IMU 차체 피치 [°]')
    ax.axhline(3.0, color='#c00000', ls='--', lw=0.9, label='steady_pitch_deg 3°')
    ax.axhline(-3.0, color='#c00000', ls='--', lw=0.9)
    if active.any():
        ax.scatter(ts[active], pitch[active], s=16, color='#e69138', zorder=3, label='언덕 상태(≠flat)')
    ax.set_xlabel('시간 [s]')
    ax.set_ylabel('피치 [°]')
    ax.set_title(f'{name}: 기본값 언덕 처리 (프레임 {len(rec)}, hill-active {int(active.sum())} = '
                 f'{100.0 * results["기본"]["hill_active_frac"]:.1f}%)')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(alpha=0.25)

    # scene (camera + BEV) at max |body pitch| for the default condition
    ax2 = fig.add_subplot(gs[1, 0])
    if scene.get('frame') is not None:
        ax2.imshow(cv2.cvtColor(scene['frame'], cv2.COLOR_BGR2RGB))
        ax2.set_title(f'카메라  t={scene.get("t")} s\n피치 {scene.get("body", 0):.1f}°', fontsize=9)
    ax2.axis('off')
    ax3 = fig.add_subplot(gs[1, 1])
    if scene.get('line') is not None:
        img = np.zeros((*scene['line'].shape, 3), np.uint8)
        img[scene['valid'] > 0] = 210
        img[scene['line'] > 0] = (0, 0, 200)
        ax3.imshow(img)
        ax3.set_title('BEV 선 마스크 (기본값)', fontsize=9)
    ax3.axis('off')
    ax4 = fig.add_subplot(gs[1, 2])
    cond_short = [n for n, _, _ in CONDS]
    tapes = [state[n]['tape'] for n in cond_short]
    data = [[w * vision.RES * 100.0 for w in t] for t in tapes]
    ax4.boxplot([d if d else [np.nan] for d in data], tick_labels=['기본', '+IMU', 'noIMU'])
    ax4.axhline(2.0, color='#38761d', ls='-', lw=1.2, label='실제 테이프 2 cm')
    ax4.set_ylabel('BEV 테이프 폭 [cm]')
    ax4.set_title('테이프 폭 (3–6.5 m 앞)', fontsize=9)
    ax4.legend(fontsize=7)
    ax4.grid(alpha=0.25, axis='y')

    # three final maps on a common crop
    grids = [nodes[n].map.grid for n in cond_short]
    anyg = np.zeros_like(grids[0], bool)
    for g in grids:
        anyg |= g > 0
    rows, cols = np.nonzero(anyg)
    if len(rows):
        pad = 60
        i0, i1 = max(0, rows.min() - pad), min(anyg.shape[0], rows.max() + pad)
        j0, j1 = max(0, cols.min() - pad), min(anyg.shape[1], cols.max() + pad)
    else:
        i0, j0 = int(vision.BH), int(vision.BW)
        i0 = min(max(0, i0), anyg.shape[0] - 400)
        j0 = min(max(0, j0), anyg.shape[1] - 400)
        i1, j1 = i0 + 400, j0 + 400
    for c, n in enumerate(cond_short):
        axm = fig.add_subplot(gs[2, c])
        crop = nodes[n].map.grid[i0:i1, j0:j1]
        ext = [(j0 - grid_C0) * vision.RES, (j1 - grid_C0) * vision.RES,
               (i0 - grid_C0) * vision.RES, (i1 - grid_C0) * vision.RES]
        axm.imshow(crop, origin='lower', cmap='gray', extent=ext, vmin=0, vmax=255)
        mm = results[n]['map']
        axm.set_title(f'{n}\n칸 {mm["cells"]} · 고립 {mm["isolated"]} · 폭 '
                      f'{mm["width_cm"] if mm["width_cm"] is None else round(mm["width_cm"], 2)} cm', fontsize=8)
        axm.set_xlabel('odom x [m]', fontsize=7)
        axm.tick_params(labelsize=7)
    fig.tight_layout()
    png = out / f'fig_bag_{name}.png'
    fig.savefig(png, dpi=100)
    plt.close(fig)
    small_jpg(png, out / f'fig_bag_{name}_small.jpg')


grid_C0 = None


def main():
    global grid_C0
    from line_follower.line_map import C0
    grid_C0 = C0
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=str(HERE / 'out'))
    ap.add_argument('--bags', nargs='*', default=list(BAGS))
    ap.add_argument('--every', type=int, default=0, help='override the per-bag sampling')
    ap.add_argument('--max-s', type=float, default=0.0, help='override the per-bag window')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    allres = {}
    for name in a.bags:
        cfg = dict(BAGS[name])
        if a.every:
            cfg['every'] = a.every
        if a.max_s:
            cfg['max_s'] = a.max_s
        tic = time.perf_counter()
        res, nodes, state, scene = replay(ROOT / 'experiments/hill_off/in/bags' / name, **cfg)
        allres[name] = res
        draw_bag(name, res, nodes, state, scene, out)
        (out / f'summary_{name}.json').write_text(json.dumps(res, ensure_ascii=False, indent=1))
        print(name, f'{time.perf_counter() - tic:.1f}s', json.dumps(
            {k: dict(hill_active=v['hill_active'], frames=v['frames'], tape=v['tape_median_cm'],
                     cells=v['map']['cells'], iso=v['map']['isolated'], width=v['map']['width_cm'],
                     ms=v['ms_mean']) for k, v in res.items()}, ensure_ascii=False))
    (out / 'summary_all.json').write_text(json.dumps(allres, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
