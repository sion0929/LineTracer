#!/usr/bin/env python3
"""Video of the local path (/lf/local_path) judge would publish, replayed from a bench run's
perception log (offline, same planner code, no ROS).

Left: the odom line map around the robot (grey = seen, white = line), the boxes, the robot
footprint and the local path points coloured by source / confidence:
  green  1.0  on a line the camera has seen         orange 0.8  obstacle detour
  blue   0.6  remembered / bridged (no line drawn)  magenta 0.4 -> 0.1  predicted, not seen yet
Right: speed_limit and drive mode over time.

Boxes are fed like experiments/planning/obstacle_oracle.py does in the bench (TEST ONLY, R1):
map JSON box -> odom (spawn pose = odom origin) -> robot frame, sent while 0.25-1.3 m ahead and
|y| <= 0.8 m, radius = half the box diagonal.

  python3 experiments/planning/local_path_video.py out/obs_decoy3/26_02 \
      --params src/line_follower/config/rule.yaml --out out/local_path.mp4 [--from 0 --to 20]
"""
import argparse
import json
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import offline_eval as oe  # noqa: E402

for _f in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',):
    if Path(_f).exists():
        font_manager.fontManager.addfont(_f)
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']

FOOT, BACK = 0.265, 0.064
CAT = [('본 선 (1.0)', '#27ae60'), ('장애물 회피 (0.8)', '#e67e22'),
       ('기억·연결 (0.6)', '#2e86de'), ('예측 (0.4→0.1)', '#c0399b')]
MODE_COL = {'VISION_TRACKING': '#27ae60', 'MEMORY_TRACKING': '#2e86de', 'SLOWDOWN': '#e67e22'}


def cat(conf):
    if conf >= 0.99:
        return 0
    if conf >= 0.75:
        return 1
    if conf >= 0.55:
        return 2
    return 3


def rect(cx, cy, yaw, sx, sy, back=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = cx - back * c, cy - back * s
    p = np.array([[sx, sy], [-sx, sy], [-sx, -sy], [sx, -sy]]) / 2
    return np.column_stack((cx + p[:, 0] * c - p[:, 1] * s, cy + p[:, 0] * s + p[:, 1] * c))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--planner', default='judge')
    ap.add_argument('--params', default='src/line_follower/config/rule.yaml')
    ap.add_argument('--from', dest='t0', type=float, default=0.0, help='start [s of log time]')
    ap.add_argument('--to', dest='t1', type=float, default=1e9)
    ap.add_argument('--stride', type=int, default=2, help='draw every n-th camera frame')
    ap.add_argument('--fps', type=int, default=15)
    ap.add_argument('--window', type=float, default=0.9, help='half width of the map view [m]')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()

    run = Path(a.run)
    oe.set_grid_env(json.loads((run / 'perception_log/meta.json').read_text()))
    from line_follower import line_map as lm
    from line_follower.line_map import C0, RES
    from line_follower.perception.log import load as load_log
    from line_follower.planning import make_planner
    from line_follower.planning import local_path as lp
    meta, d = load_log(run / 'perception_log')
    gmap, origin, job = oe.run_meta(run)
    ov = {'map_mode': meta['settings'].get('map_mode') or 'legacy'}
    ov.update(oe.load_params(a.params))
    from line_follower import node_core
    if node_core.ParameterDescriptor is None:      # no ROS on this machine
        node_core.ParameterDescriptor = lambda *x, **k: None
    node = oe.FakeNode(ov)
    node.map = oe.make_map(node)
    lm.WIDE_TURNS = bool(node.params.get('trace_wide', False))
    node.planner = make_planner(a.planner, node)
    pl = node.planner

    # boxes in odom (spawn pose = odom origin)
    ox, oy, oth = origin
    c0, s0 = math.cos(-oth), math.sin(-oth)
    boxes = []
    for o in gmap.get('obstacles', []):
        bx, by, _, _, _, byaw = o['pose']
        dx, dy = bx - ox, by - oy
        X, Y = c0 * dx - s0 * dy, s0 * dx + c0 * dy
        boxes.append((X, Y, byaw - oth, o['size'][0], o['size'][1], 0.5 * math.hypot(o['size'][0], o['size'][1])))

    t_log = d['t'] - d['t'][0]
    hist_t, hist_v, hist_m = [], [], []
    with tempfile.TemporaryDirectory() as td:
        fd = Path(td)
        n_img = 0
        used_idx = np.nonzero(d['used'])[0]
        for kk, i in enumerate(used_idx):
            pose = tuple(float(v) for v in d['pose'][i])
            node.map.update(d['line'][i].astype(np.uint8) * 255, d['valid'][i].astype(np.uint8) * 255, pose)
            node.pose = pose
            node.travel = float(d['travel'][i])
            dets = []
            for X, Y, _, _, _, r in boxes:
                rx, ry = node.to_robot(X, Y)
                if 0.25 <= rx <= 1.3 and abs(ry) <= 0.8:
                    dets.append((rx, ry, r, 1.0))
            if dets and getattr(pl, 'obs', None) is not None:
                pl.obs.add_robot_frame(dets, pose, time.monotonic())
            pl.replan()
            loc = getattr(pl, 'last_local', None)
            if loc is None:
                continue
            pts = loc['points']
            near = [p[2] for p in pts[:15]]
            if any(0.75 <= p[3] < 0.99 for p in pts):
                mode = 'SLOWDOWN'
            elif near and near.count(lp.OBSERVED) >= 0.6 * len(near):
                mode = 'VISION_TRACKING'
            else:
                mode = 'MEMORY_TRACKING'
            tt = float(t_log[i])
            hist_t.append(tt)
            hist_v.append(loc['speed_limit'])
            hist_m.append(mode)
            if not (a.t0 <= tt <= a.t1) or kk % a.stride:
                continue

            fig = plt.figure(figsize=(13.6, 6.6), dpi=100)
            ax = fig.add_axes([0.03, 0.06, 0.50, 0.84])
            ax2 = fig.add_axes([0.60, 0.50, 0.37, 0.36])
            ax3 = fig.add_axes([0.60, 0.07, 0.37, 0.30])
            w = a.window
            cx, cy = pose[0], pose[1]
            ci, cj = int(round(cy / RES)) + C0, int(round(cx / RES)) + C0
            h = int(w / RES)
            sl = (slice(ci - h, ci + h), slice(cj - h, cj + h))
            img = np.full((2 * h, 2 * h, 3), 0.93)
            img[node.map.seen[sl] > 0] = (0.55, 0.55, 0.55)
            img[node.map.grid[sl] > 0] = (1.0, 1.0, 1.0)
            ext = ((cj - h - C0 - 0.5) * RES, (cj + h - C0 - 0.5) * RES,
                   (ci - h - C0 - 0.5) * RES, (ci + h - C0 - 0.5) * RES)
            ax.imshow(img, origin='lower', extent=ext, interpolation='nearest')
            for X, Y, yaw, sx, sy, r in boxes:
                ax.add_patch(Polygon(rect(X, Y, yaw, sx, sy), closed=True, fc='#7f1d1d', ec='k', zorder=3))
            ax.add_patch(Polygon(rect(pose[0], pose[1], pose[2], FOOT, FOOT, BACK), closed=True,
                                 fc='#f1c40f', ec='k', alpha=0.45, zorder=4))
            P = np.array([(p[0], p[1]) for p in pts])
            ax.plot(P[:, 0], P[:, 1], color='k', lw=0.8, alpha=0.5, zorder=5)
            for k in range(4):
                sel = [j for j, p in enumerate(pts) if cat(p[3]) == k]
                if not sel:
                    continue
                al = [min(1.0, 0.3 + pts[j][3]) for j in sel] if k == 3 else None
                ax.scatter(P[sel, 0], P[sel, 1], s=22, c=CAT[k][1], edgecolors='k', linewidths=0.3,
                           alpha=al, zorder=6)
            # target point 0.25 m along the path (what control steers to)
            acc = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))))
            kt = int(np.searchsorted(acc, pl.LOCAL_TARGET))
            if kt < len(P):
                ax.scatter([P[kt, 0]], [P[kt, 1]], s=160, marker='*', c='#e74c3c', edgecolors='k', zorder=7)
            ax.set_xlim(cx - w, cx + w)
            ax.set_ylim(cy - w, cy + w)
            ax.set_aspect('equal')
            ax.set_xticks([])
            ax.set_yticks([])
            handles = [Line2D([], [], marker='o', ls='', color=c, markeredgecolor='k', label=n) for n, c in CAT]
            handles += [Line2D([], [], marker='*', ls='', color='#e74c3c', markeredgecolor='k', ms=12,
                               label='목표점 (0.25 m 앞)'),
                        Line2D([], [], marker='s', ls='', color='#7f1d1d', label='장애물'),
                        Line2D([], [], marker='s', ls='', color='#f1c40f', alpha=0.6, label='로봇')]
            ax.legend(handles=handles, loc='lower left', fontsize=9, framealpha=0.85)
            n_pred = loc['predicted']
            fig.suptitle(f'/lf/local_path  ({job.get("map", "").split("/")[-1]})   t = {tt:5.1f} s   '
                         f'경로 끝: {node.path_end}', fontsize=14)
            ax.set_title(f'점 {len(pts)}개 (예측 {n_pred}개)   지도: 회색 = 본 곳, 흰색 = 선', fontsize=10)
            # speed limit history
            ax2.plot(hist_t, hist_v, color='#34495e', lw=1.5)
            ax2.axhline(0.15, color='#e67e22', ls=':', lw=1)
            ax2.set_xlim(max(0.0, tt - 20), max(20.0, tt))
            ax2.set_ylim(0, 0.28)
            ax2.set_ylabel('speed_limit [m/s]')
            ax2.set_title(f'speed_limit = {loc["speed_limit"]:.2f} m/s', fontsize=12)
            ax2.grid(alpha=0.3)
            # mode strip
            for t_a, t_b, m in zip(hist_t[:-1], hist_t[1:], hist_m[:-1]):
                if t_b >= tt - 20:
                    ax3.axvspan(t_a, t_b, color=MODE_COL[m], lw=0)
            ax3.set_xlim(max(0.0, tt - 20), max(20.0, tt))
            ax3.set_yticks([])
            ax3.set_xlabel('t [s]')
            ax3.set_title(f'mode = {mode}', fontsize=12, color=MODE_COL[mode])
            ax3.legend(handles=[Line2D([], [], lw=8, color=c, label=m) for m, c in MODE_COL.items()],
                       loc='upper center', bbox_to_anchor=(0.5, -0.35), ncol=3, fontsize=8, frameon=False)
            fig.savefig(fd / f'f{n_img:05d}.png')
            plt.close(fig)
            n_img += 1
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(a.fps), '-i', str(fd / 'f%05d.png'),
                        '-vf', 'scale=trunc(iw/2)*2:trunc(ih/2)*2', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                        a.out], check=True)
    modes = {m: hist_m.count(m) for m in MODE_COL}
    print(f'{a.out}: {n_img} frames; replanned {len(hist_t)}; modes {modes}; '
          f'speed_limit min {min(hist_v):.2f} mean {np.mean(hist_v):.2f}')


if __name__ == '__main__':
    main()
