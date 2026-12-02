#!/usr/bin/env python3
"""Video of the local path (/lf/local_path) judge would publish, replayed from a bench run's
perception log (offline, same planner code, no ROS).

Left: the odom line map around the robot (grey = seen, white = line), the robot footprint and
the local path points coloured by source / confidence:
  green  1.0  on a line the camera has seen         blue    0.6  remembered / bridged (no line drawn)
  magenta 0.4 -> 0.1  predicted, not seen yet       red star     target point 0.25 m along
Right: speed_limit and drive mode over time.

  python3 experiments/planning/local_path_video.py out/lp_smoke/01_01 \
      --params src/line_follower/config/rule.yaml --out out/local_path.mp4 [--from 0 --to 20]
"""
import argparse
import json
import math
import subprocess
import sys
import tempfile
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
CAT = [('본 선 (1.0)', '#27ae60'), ('기억·연결 (0.6)', '#2e86de'), ('예측 (0.4→0.1)', '#c0399b')]
MODE_COL = {'VISION_TRACKING': '#27ae60', 'MEMORY_TRACKING': '#2e86de'}


def cat(conf):
    if conf >= 0.99:
        return 0
    if conf >= 0.55:
        return 1
    return 2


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
    ap.add_argument('--camera', action='store_true',
                    help='add the robot camera (<run>/camera/, run_judge_cam.py) with the local path drawn on it')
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

    t_log = d['t'] - d['t'][0]
    cam = None
    if a.camera:
        from line_follower import vision
        import cv2
        rows = [ln.split() for ln in (run / 'camera/stamps.txt').read_text().splitlines() if ln.strip()]
        cam = (np.array([float(r[1]) for r in rows]), [run / 'camera' / r[0] for r in rows])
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
            pl.replan()
            loc = getattr(pl, 'last_local', None)
            if loc is None:
                continue
            pts = loc['points']
            mode = 'VISION_TRACKING' if lp.mode(loc) == lp.VISION_TRACKING else 'MEMORY_TRACKING'
            tt = float(t_log[i])
            hist_t.append(tt)
            hist_v.append(loc['speed_limit'])
            hist_m.append(mode)
            if not (a.t0 <= tt <= a.t1) or kk % a.stride:
                continue

            if cam is None:
                fig = plt.figure(figsize=(13.6, 6.6), dpi=100)
                ax = fig.add_axes([0.03, 0.06, 0.50, 0.84])
                ax2 = fig.add_axes([0.60, 0.50, 0.37, 0.36])
                ax3 = fig.add_axes([0.60, 0.07, 0.37, 0.30])
            else:
                fig = plt.figure(figsize=(19.2, 7.2), dpi=100)
                axc = fig.add_axes([0.005, 0.13, 0.335, 0.745])
                ax = fig.add_axes([0.35, 0.06, 0.30, 0.80])
                ax2 = fig.add_axes([0.70, 0.52, 0.285, 0.34])
                ax3 = fig.add_axes([0.70, 0.10, 0.285, 0.28])
                k = int(np.searchsorted(cam[0], float(d['t'][i]), side='right')) - 1
                frame = cv2.imread(str(cam[1][max(0, k)]))
                frame = cv2.resize(frame, (640, 480))[:, :, ::-1].copy()
                th = float(d['pitch'][i]) if np.isfinite(d['pitch'][i]) else 0.0
                uv, cf = [], []
                for x, y, _, c in pts:
                    rx, ry = node.to_robot(x, y)
                    if rx < vision.CAM_X + 0.12:
                        continue
                    u, v = vision.ground_to_image(rx, ry, th)
                    if -50 < u < 690 and -50 < v < 530:
                        uv.append((u * 640 / vision.W, v * 480 / vision.H))
                        cf.append(c)
                axc.imshow(frame)
                if uv:
                    U = np.array(uv)
                    axc.plot(U[:, 0], U[:, 1], color='#8e44ad', lw=2.5, alpha=0.9, zorder=3)
                    axc.scatter(U[:, 0], U[:, 1], s=[14 + 30 * c for c in cf], c='#8e44ad',
                                alpha=[max(0.25, min(1.0, c)) for c in cf], edgecolors='white',
                                linewidths=0.4, zorder=4)
                axc.set_xlim(0, 640)
                axc.set_ylim(480, 0)
                axc.set_xticks([])
                axc.set_yticks([])
                axc.set_title('주행 카메라 + local path (보라, 진할수록 신뢰도 높음)', fontsize=12)
                fig.text(0.01, 0.06, '카메라 0.31 m 안은 사각지대라 경로가 화면 아래로 사라짐 · '
                         '평면 투영이라 언덕에서는 위치가 약간 어긋남', fontsize=9, color='0.3')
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
            ax.add_patch(Polygon(rect(pose[0], pose[1], pose[2], FOOT, FOOT, BACK), closed=True,
                                 fc='#f1c40f', ec='k', alpha=0.45, zorder=4))
            P = np.array([(p[0], p[1]) for p in pts])
            ax.plot(P[:, 0], P[:, 1], color='k', lw=0.8, alpha=0.5, zorder=5)
            for k in range(3):
                sel = [j for j, p in enumerate(pts) if cat(p[3]) == k]
                if not sel:
                    continue
                al = [min(1.0, 0.3 + pts[j][3]) for j in sel] if k == 2 else None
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
                        Line2D([], [], marker='s', ls='', color='#f1c40f', alpha=0.6, label='로봇')]
            ax.legend(handles=handles, loc='lower left', fontsize=9, framealpha=0.85)
            n_pred = loc['predicted']
            fig.suptitle(f'/lf/local_path  ({job.get("map", "").split("/")[-1]})   t = {tt:5.1f} s   '
                         f'경로 끝: {node.path_end}', fontsize=14)
            ax.set_title(f'점 {len(pts)}개 (예측 {n_pred}개)   지도: 회색 = 본 곳, 흰색 = 선', fontsize=10)
            # speed limit history
            ax2.plot(hist_t, hist_v, color='#34495e', lw=1.5)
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
                       loc='upper center', bbox_to_anchor=(0.5, -0.35), ncol=2, fontsize=8, frameon=False)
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
