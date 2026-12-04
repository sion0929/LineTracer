#!/usr/bin/env python3
"""Replay the official_real Isaac captures (camera.mp4 + perception_log) for 3 conditions.

The perception log gives the per-frame pose, camera pitch, IMU pitch, elevation and slope of
the recorded V4 run, so the video can be replayed through the real PerceptionStage without
guessing the motion. The script then runs the rule planner on each map so the path difference is
visible too.

Conditions: 기본 (hill_off False), hill_off+IMU (True/True), hill_off noIMU (True/False).

    PYTHONPATH=src/line_follower:experiments \
      taskset -c 0-7 nice -n 10 <lf_b_dl python> experiments/hill_off/replay_official.py
"""
import argparse
import json
import math
import os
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

from line_follower import vision  # noqa: E402
import line_follower.node_core as node_core  # noqa: E402
from line_follower.node_core import Frames, path_len  # noqa: E402
from line_follower.perception.log import load as load_log  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402
from line_follower.perception.stage import PerceptionStage, REST_PITCH  # noqa: E402
from line_follower.planning import make_planner  # noqa: E402

FONT_PATH = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
if Path(FONT_PATH).is_file():
    matplotlib.rcParams['font.family'] = font_manager.FontProperties(fname=FONT_PATH).get_name()
matplotlib.rcParams['axes.unicode_minus'] = False

RUNS = ('AB', 'BA')
CONDS = [('기본', False, True), ('hill_off+IMU', True, True), ('hill_off noIMU', True, False)]
DEG = 180.0 / math.pi
from line_follower.line_map import C0  # noqa: E402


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


def sim_params(hill_off, imu_proj):
    vals = build_defaults()
    cfg = yaml.safe_load(open(ROOT / 'src/line_follower/config/rule.yaml', encoding='utf-8'))
    vals.update(cfg['follower_node']['ros__parameters'])
    vals['use_sim_time'] = True
    vals['hill_off'] = bool(hill_off)
    vals['hill_off_imu_proj'] = bool(imu_proj)
    return vals


class VideoNode(Frames):
    """The log's pose/pitch per frame + the real perception stage and rule planner."""

    def __init__(self, values):
        self.values = dict(values)
        self.pose = None
        self.travel = 0.0
        self.pitch_f = 0.0
        self.pitch_used = 0.0
        self.body_pitch = 0.0
        self.rest_pitch = REST_PITCH
        self.rock = 0.0
        self.rock_fast = 0.0
        self.elev = 0.0
        self.slope_state = 'flat'
        self.done = False
        self.rocking = False
        self.on_deck = False
        self.last_obstacle = None
        self.last_observation = None
        self.obstacles = []
        self.restorer = None
        self.far_stats = [0, 0]
        self.path = []
        self.path_end = 'open'
        self.t_point = None
        self.n_restored = 0
        self.controller = SimpleNamespace(confirm_finish=lambda *a, **k: True)
        self.map = PerceptionStage.make_map(self)
        self.perception = make_perception(self.values.get('perception', 'rule'), self)
        self.stage = PerceptionStage(self)
        self.planner = make_planner(self.values.get('planner', 'rule'), self)

    def has_parameter(self, k):
        return k in self.values

    def get_parameter(self, k):
        return SimpleNamespace(value=self.values[k])

    def get_name(self):
        return 'follower_node'

    def get_logger(self):
        return _Logger()

    def pose_at(self, ts):
        return self.pose

    def body_pitch_at(self, ts):
        return self.body_pitch

    def pitch_at(self, ts):
        return self.pitch_used

    def set_frame(self, j, arrays):
        self.pose = tuple(float(v) for v in arrays['pose'][j])
        self.travel = float(arrays['travel'][j])
        self.pitch_f = float(np.nan_to_num(arrays['imu_pitch'][j]))
        self.pitch_used = float(arrays['pitch'][j])
        self.body_pitch = float(np.nan_to_num(arrays['body_pitch'][j], nan=self.pitch_f))
        self.elev = float(np.nan_to_num(arrays['elev'][j]))
        self.rock = 0.0
        self.rock_fast = 0.0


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
            if int(stats[i, cv2.CC_STAT_AREA]) >= 20:
                widths.append(float(2.0 * dist[lab == i].max() * vision.RES * 100.0))
    isolated = int(sum(1 for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] <= 8))
    return dict(cells=int(binary.sum()), components=int(max(0, n - 1)), isolated=isolated,
                width_cm=float(np.median(widths)) if widths else None, n_width=len(widths))


def replay(tag):
    run = ROOT / 'experiments/hill_off/in/runs_video' / f'V4_official_real_{tag}_r101'
    meta, arrays = load_log(run / 'perception_log')
    nodes = {name: VideoNode(sim_params(h, i)) for name, h, i in CONDS}
    state = {name: dict(tape=[], ms=[], plen=[], ptime=[], rec=[]) for name, _, _ in CONDS}
    cap = cv2.VideoCapture(str(run / 'camera.mp4'))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    lt = arrays['t']
    k = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t = k / fps
        j = int(np.clip(np.searchsorted(lt, t), 0, len(lt) - 1))
        if j and abs(lt[j - 1] - t) < abs(lt[j] - t):
            j -= 1
        height, width = frame.shape[:2]
        msg = SimpleNamespace(encoding='bgr8', height=height, width=width, data=frame.tobytes(),
                              header=SimpleNamespace(stamp=SimpleNamespace(
                                  sec=int(t), nanosec=int((t % 1) * 1e9))))
        for name, _, _ in CONDS:
            node = nodes[name]
            s = state[name]
            node.set_frame(j, arrays)
            tic = time.perf_counter()
            used = node.stage.process(msg)
            s['ms'].append((time.perf_counter() - tic) * 1e3)
            if used:
                node.planner.replan()
            obs = node.last_observation
            if obs is not None:
                s['tape'] += tape_runs(obs.line)
            s['plen'].append(path_len(node.path))
            s['ptime'].append(t)
            if used:
                s['rec'].append(dict(t=t, state=node.slope_state, body=node.body_pitch * DEG,
                                     pitch=obs.pitch * DEG if obs is not None else None,
                                     travel=node.travel, plen=path_len(node.path)))
        k += 1
    cap.release()
    res = {}
    final_paths = {}
    for name, _, _ in CONDS:
        node = nodes[name]
        s = state[name]
        tape_cm = [w * vision.RES * 100.0 for w in s['tape']]
        active = sum(1 for r in s['rec'] if r['state'] != 'flat')
        res[name] = dict(frames=len(s['plen']), hill_active=active,
                         hill_active_frac=float(active / max(1, len(s['rec']))),
                         tape_n=len(tape_cm),
                         tape_median_cm=float(np.median(tape_cm)) if tape_cm else None,
                         map=map_metrics(node.map.grid),
                         path_len_m=float(s['plen'][-1]) if s['plen'] else 0.0,
                         path_len_mean_m=float(np.mean(s['plen'])) if s['plen'] else 0.0,
                         ms_mean=float(np.mean(s['ms'])) if s['ms'] else None,
                         ms_p95=float(np.percentile(s['ms'], 95)) if s['ms'] else None)
        final_paths[name] = list(node.path)
    return res, nodes, state, final_paths, arrays


def draw(tag, res, nodes, state, final_paths, arrays, out):
    conds = [n for n, _, _ in CONDS]
    grids = [nodes[n].map.grid for n in conds]
    anyg = np.zeros_like(grids[0], bool)
    for g in grids:
        anyg |= g > 0
    rows, cols = np.nonzero(anyg)
    if len(rows):
        pad = 80
        i0, i1 = max(0, rows.min() - pad), min(anyg.shape[0], rows.max() + pad)
        j0, j1 = max(0, cols.min() - pad), min(anyg.shape[1], cols.max() + pad)
    else:
        i0 = j0 = 1000
        i1 = j1 = 1400
    fig = plt.figure(figsize=(15, 8.6))
    gs = fig.add_gridspec(2, 3, height_ratios=[1.5, 1.0])
    for c, n in enumerate(conds):
        ax = fig.add_subplot(gs[0, c])
        ext = [(j0 - C0) * vision.RES, (j1 - C0) * vision.RES,
               (i0 - C0) * vision.RES, (i1 - C0) * vision.RES]
        ax.imshow(nodes[n].map.grid[i0:i1, j0:j1], origin='lower', cmap='gray', extent=ext, vmin=0, vmax=255)
        p = final_paths[n]
        if len(p) > 1:
            ax.plot([q[0] for q in p], [q[1] for q in p], color='#c00000', lw=1.2)
        mm = res[n]['map']
        ax.set_title(f'{n}\n칸 {mm["cells"]} · 고립 {mm["isolated"]} · 폭 '
                     f'{None if mm["width_cm"] is None else round(mm["width_cm"], 2)} cm · '
                     f'경로 {res[n]["path_len_m"]:.2f} m', fontsize=8.5)
        ax.set_xlabel('odom x [m]', fontsize=8)
        ax.set_ylabel('odom y [m]', fontsize=8)
        ax.tick_params(labelsize=7)
    axp = fig.add_subplot(gs[1, 0])
    for n in conds:
        axp.plot(state[n]['ptime'], state[n]['plen'], lw=0.9, label=n)
    axp.set_xlabel('시간 [s]')
    axp.set_ylabel('앞을 본 경로 길이 [m]')
    axp.set_title('경로 길이 (프레임별)', fontsize=9)
    axp.legend(fontsize=7)
    axp.grid(alpha=0.25)
    axt = fig.add_subplot(gs[1, 1])
    data = [[w * vision.RES * 100.0 for w in state[n]['tape']] or [np.nan] for n in conds]
    axt.boxplot(data, tick_labels=['기본', '+IMU', 'noIMU'])
    axt.axhline(2.0, color='#38761d', lw=1.2, label='실제 2 cm')
    axt.set_ylabel('BEV 테이프 폭 [cm]')
    axt.set_title('테이프 폭', fontsize=9)
    axt.legend(fontsize=7)
    axt.grid(alpha=0.25, axis='y')
    axtx = fig.add_subplot(gs[1, 2])
    axtx.axis('off')
    lines = ['조건             칸수  고립  폭cm  경로m  ms']
    for n in conds:
        r = res[n]
        lines.append(f'{n:<15} {r["map"]["cells"]:5d} {r["map"]["isolated"]:4d} '
                     f'{(r["map"]["width_cm"] or 0):5.2f} {r["path_len_m"]:5.2f} {r["ms_mean"]:4.2f}')
    axtx.text(0.0, 0.9, '\n'.join(lines), va='top', fontsize=8.5)
    axtx.set_title(f'{tag}: 수치 요약', fontsize=9)
    fig.suptitle(f'V4_official_real_{tag}: 세 조건 지도·경로 (공식 트랙 Isaac 주행)', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    png = out / f'fig_official_{tag}.png'
    fig.savefig(png, dpi=100)
    plt.close(fig)
    from PIL import Image
    im = Image.open(png).convert('RGB')
    im.thumbnail((1500, 1500))
    im.save(out / f'fig_official_{tag}_small.jpg', quality=80, optimize=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=str(HERE / 'out'))
    ap.add_argument('--runs', nargs='*', default=list(RUNS))
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    allres = {}
    for tag in a.runs:
        tic = time.perf_counter()
        res, nodes, state, paths, arrays = replay(tag)
        draw(tag, res, nodes, state, paths, arrays, out)
        allres[tag] = res
        (out / f'summary_official_{tag}.json').write_text(json.dumps(res, ensure_ascii=False, indent=1))
        print(tag, f'{time.perf_counter() - tic:.1f}s', json.dumps(
            {k: dict(frames=v['frames'], active=v['hill_active'], tape=v['tape_median_cm'],
                     cells=v['map']['cells'], iso=v['map']['isolated'], width=v['map']['width_cm'],
                     path=v['path_len_m'], ms=v['ms_mean']) for k, v in res.items()}, ensure_ascii=False))
    (out / 'summary_official_all.json').write_text(json.dumps(allres, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
