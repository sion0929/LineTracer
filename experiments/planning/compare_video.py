#!/usr/bin/env python3
"""Side-by-side top-down video of two bench runs on the same map (e.g. judge:noavoid vs judge).

Draws the painted lines, the boxes (map JSON 'obstacles'), the Waffle Pi footprint
(0.265 m square, centre 6.4 cm behind the axle) and its trail from telemetry.npz (simulator
pose: evaluation only, R1). The footprint turns red while it overlaps a box.

  python3 experiments/planning/compare_video.py out/obs_decoy3/11_03 out/obs_decoy3/26_02 \
      --labels '회피 없음' 'judge 회피' --out out/compare.mp4 [--more A B ...]
"""
import argparse
import json
import subprocess
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

from matplotlib import font_manager  # noqa: E402
for _f in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',):
    if Path(_f).exists():
        font_manager.fontManager.addfont(_f)
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
FOOT, BACK = 0.265, 0.064
FPS = 20


def load(run):
    run = Path(run)
    res = json.loads((run / 'result.json').read_text())
    tel = np.load(run / 'telemetry.npz')
    cols = [str(c) for c in tel['columns']]
    d = tel['data']
    mp = Path(res['map'].replace('/ws/', ''))
    meta = json.loads(mp.with_suffix('.json').read_text())
    return dict(res=res, t=d[:, cols.index('t')], x=d[:, cols.index('x')], y=d[:, cols.index('y')],
                yaw=d[:, cols.index('yaw')], meta=meta, map=mp.stem)


def rect(cx, cy, yaw, sx, sy, back=0.0):
    c, s = np.cos(yaw), np.sin(yaw)
    cx, cy = cx - back * c, cy - back * s
    pts = np.array([[sx, sy], [-sx, sy], [-sx, -sy], [sx, -sy]]) / 2
    return np.column_stack((cx + pts[:, 0] * c - pts[:, 1] * s, cy + pts[:, 0] * s + pts[:, 1] * c))


def overlap(a, b):
    """Separating axis test for two convex quads."""
    for poly in (a, b):
        for i in range(4):
            e = poly[(i + 1) % 4] - poly[i]
            n = np.array([-e[1], e[0]])
            pa, pb = a @ n, b @ n
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def boxes(meta):
    out = []
    for o in meta.get('obstacles', []):
        x, y, _, _, _, yaw = o['pose']
        out.append(rect(x, y, yaw, o['size'][0], o['size'][1]))
    return out


def draw_static(ax, meta):
    for key in ('painted', 'markings'):
        for p in meta.get(key, []) or []:
            p = np.asarray(p, float)
            if len(p):
                ax.plot(p[:, 0], p[:, 1], color='0.15', lw=2.2, solid_capstyle='round', zorder=1)
    cl = np.asarray(meta['centerline'], float)
    ax.plot(cl[:, 0], cl[:, 1], color='0.15', lw=2.2, zorder=1)
    for b in boxes(meta):
        ax.add_patch(Polygon(b, closed=True, fc='#c0392b', ec='k', alpha=0.85, zorder=3))


def scene(runs, labels, frames_dir, start_idx, window=1.0, title=''):
    """Frames following the first box of the map: from 1.2 m before it to 1.0 m after it."""
    meta = runs[0]['meta']
    bx = boxes(meta)
    b0 = np.mean(bx[0], axis=0)
    arc = np.asarray(meta['arc_m'], float)
    cl = np.asarray(meta['centerline'], float)[:, :2]
    s_box = arc[np.argmin(np.hypot(*(cl - b0).T))]
    # time range: union over runs of the time spent near the box
    spans = []
    for r in runs:
        sr = np.array([arc[np.argmin(np.hypot(*(cl - p).T))] for p in np.column_stack((r['x'], r['y']))])
        near = np.nonzero((sr > s_box - 1.2) & (sr < s_box + 1.0))[0]
        spans.append((r['t'][near[0]], r['t'][near[-1]]) if len(near) else (r['t'][0], r['t'][-1]))
    t0 = min(s[0] for s in spans)
    t1 = max(s[1] for s in spans) + 1.0
    ts = np.arange(t0, t1, 1.0 / FPS)
    hit_any = [False] * len(runs)
    idx = start_idx
    for tt in ts:
        fig, axes = plt.subplots(1, len(runs), figsize=(6.4 * len(runs), 6.4), dpi=100)
        fig.suptitle(f'{title}   t = {tt:5.1f} s', fontsize=15)
        for k, (ax, r, lab) in enumerate(zip(axes, runs, labels)):
            draw_static(ax, r['meta'])
            i = int(np.searchsorted(r['t'], tt))
            ended = i >= len(r['t'])
            i = min(i, len(r['t']) - 1)
            ax.plot(r['x'][:i + 1], r['y'][:i + 1], color='#2980b9', lw=2.0, zorder=2)
            fp = rect(r['x'][i], r['y'][i], r['yaw'][i], FOOT, FOOT, back=BACK)
            hit = any(overlap(fp, b) for b in bx)
            hit_any[k] |= hit
            ax.add_patch(Polygon(fp, closed=True, fc='#e74c3c' if hit else '#3498db', ec='k',
                                 alpha=0.6, zorder=4))
            ax.arrow(r['x'][i], r['y'][i], 0.12 * np.cos(r['yaw'][i]), 0.12 * np.sin(r['yaw'][i]),
                     width=0.012, color='k', zorder=5)
            res = r['res']
            status = ''
            if hit_any[k]:
                status = '상자 충돌'
            if ended:
                status = ('완주' if res['complete'] else f'종료: {res["reason"]}') + \
                    (' (충돌 있음)' if res.get('collision_count') else '')
            ax.set_title(f'{lab}\n{status}', fontsize=13,
                         color='#c0392b' if hit_any[k] and not res['complete'] else 'k')
            ax.set_xlim(b0[0] - window * 1.3, b0[0] + window * 1.3)
            ax.set_ylim(b0[1] - window * 1.3, b0[1] + window * 1.3)
            ax.set_aspect('equal')
            ax.set_facecolor('#f4f1ea')
            ax.tick_params(labelsize=8)
        fig.tight_layout()
        fig.savefig(frames_dir / f'f{idx:05d}.png')
        plt.close(fig)
        idx += 1
    return idx


def summary_frame(runs, labels, frames_dir, idx, title, seconds=3.0):
    fig, axes = plt.subplots(1, len(runs), figsize=(6.4 * len(runs), 6.4), dpi=100)
    fig.suptitle(f'{title}   전체 경로', fontsize=15)
    for ax, r, lab in zip(axes, runs, labels):
        draw_static(ax, r['meta'])
        ax.plot(r['x'], r['y'], color='#2980b9', lw=2.0, zorder=2)
        res = r['res']
        ax.set_title(f'{lab}\n{"완주" if res["complete"] else res["reason"]}, '
                     f'충돌 {res.get("collision_count", 0)}회, 진행 {res["progress_m"]:.1f} m', fontsize=12)
        ax.set_aspect('equal')
        ax.set_facecolor('#f4f1ea')
        ax.tick_params(labelsize=8)
    fig.tight_layout()
    fig.savefig(frames_dir / f'f{idx:05d}.png')
    plt.close(fig)
    src = frames_dir / f'f{idx:05d}.png'
    for _ in range(int(seconds * FPS) - 1):
        idx += 1
        (frames_dir / f'f{idx:05d}.png').symlink_to(src)
    return idx + 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('a')
    ap.add_argument('b')
    ap.add_argument('--more', nargs='*', default=[], help='further pairs A B A B ...')
    ap.add_argument('--labels', nargs=2, default=['A', 'B'])
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    pairs = [(a.a, a.b)] + list(zip(a.more[::2], a.more[1::2]))
    with tempfile.TemporaryDirectory() as td:
        fd = Path(td)
        idx = 0
        for pa, pb in pairs:
            runs = [load(pa), load(pb)]
            title = runs[0]['map']
            idx = scene(runs, a.labels, fd, idx, title=title)
            idx = summary_frame(runs, a.labels, fd, idx, title)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', str(fd / 'f%05d.png'),
                        '-vf', 'scale=trunc(iw/2)*2:trunc(ih/2)*2', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                        a.out], check=True)
    print(a.out)


if __name__ == '__main__':
    main()
