#!/usr/bin/env python3
"""Figures for experiments/hill_roi/RESULT.md (G1-G3).

fig_view_series.png  view distance over time, 4 V4 bags (before HEAD / after ROI crop / pre-hill-deletion)
fig_roi_area.png     one camera frame: full-screen processing area vs the ROI crop actually warped
fig_corner_map.png   fwd_v4_222546 first-corner map, before hill deletion vs after (identical to HEAD)
fig_time.png         per-frame perception time (mean / p95) before vs after
"""
import json
import sys
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'line_follower'))
from line_follower import vision  # noqa: E402

OUT = HERE / 'out'
MAXB = 512 * 1024
BAGS = [('v4_221725', 'v4_20261204T221725', None),
        ('fwd_222546', 'fwd_v4_20261204T222546', 121.19),
        ('rev_224028', 'rev_v4_20261204T224028', None),
        ('fwd_230704', 'fwd_v4_20261204T230704', None)]


def load(name, label):
    d = np.load(OUT / f'{label}_{name}.npz')
    bw = int(d['bw'])
    line = np.unpackbits(d['line'], axis=2)[:, :, :bw].astype(bool)
    return dict(t=d['t'], view=d['view'], ms=d['ms'], line=line,
                valid=np.unpackbits(d['valid'], axis=2)[:, :, :bw].astype(bool))


def save(fig, name):
    fig.savefig(HERE / name, dpi=110, bbox_inches='tight', metadata={'Software': None})
    plt.close(fig)
    print(name, (HERE / name).stat().st_size)


def fig_view_series():
    fig, axes = plt.subplots(2, 2, figsize=(12, 6), sharey=True)
    for ax, (short, bag, corner) in zip(axes.flat, BAGS):
        o, n = load(short, 'old'), load(short, 'new')
        ax.plot(o['t'], o['view'], lw=4.0, color='tab:blue', alpha=0.35, label='before (HEAD, fixed 1.0 m)')
        ax.plot(n['t'], n['view'], lw=1.2, ls='--', color='tab:red', label='after (ROI crop)')
        if corner is not None:
            ax.axvspan(corner - 4.8, corner, color='gold', alpha=0.25)
            ax.axvline(corner, color='k', ls=':', lw=1)
            p = OUT / f'prehill_{short}.npz'
            if p.exists():
                d = np.load(p)
                ax.plot(d['t'], d['view'], lw=1.0, color='0.45', ls=':',
                        label='before hill deletion (main V4)')
            ax.text(corner - 4.8, 1.16, '4.8 s', fontsize=8, color='0.35')
        ax.set_title(short)
        ax.set_ylim(0.0, 1.32)
        ax.set_xlabel('bag time [s]')
        ax.grid(alpha=0.3)
    axes[0, 0].set_ylabel('view (furthest valid) [m]')
    axes[1, 0].set_ylabel('view (furthest valid) [m]')
    handles, labels = [], []
    for ax in axes.flat:
        for h, lab in zip(*ax.get_legend_handles_labels()):
            if lab not in labels:
                handles.append(h)
                labels.append(lab)
    fig.legend(handles, labels, loc='lower center', ncol=3, frameon=False)
    fig.suptitle('Fixed view after deleting the hill range switches; ROI crop keeps it', y=1.00)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    save(fig, 'fig_view_series.png')


def fig_roi_area():
    snap = np.load(OUT / 'snap_new.npz')
    bgr, pitch = snap['bgr'], float(snap['pitch'])
    u0, u1, v0, v1 = vision._roi_box(pitch, 1.0)
    dim = bgr.copy()
    dim[:v0] = (dim[:v0] * 0.30).astype(np.uint8)
    dim[v1:] = (dim[v1:] * 0.30).astype(np.uint8)
    dim[:, :u0] = (dim[:, :u0] * 0.30).astype(np.uint8)
    dim[:, u1:] = (dim[:, u1:] * 0.30).astype(np.uint8)
    cv2.rectangle(dim, (u0, v0), (u1 - 1, v1 - 1), (0, 220, 0), 2)
    k = max(1, v0 - 3)                                        # everything above the ROI
    dim[:k] = 60                                              # hide the upper camera part (people)
    crop = bgr[v0:v1, u0:u1].copy()
    kc = max(1, int(round(0.25 * crop.shape[0])))
    crop[:kc] = cv2.GaussianBlur(crop[:kc], (41, 41), 0)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    for ax, img, title in (
            (axes[0], cv2.cvtColor(dim, cv2.COLOR_BGR2RGB),
             f'full frame {vision.W}x{vision.H} = {vision.W * vision.H / 1e3:.0f}k px'),
            (axes[1], cv2.cvtColor(crop, cv2.COLOR_BGR2RGB),
             f'ROI crop {u1 - u0}x{v1 - v0} = {(u1 - u0) * (v1 - v0) / 1e3:.0f}k px')):
        ax.imshow(img)
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(title, fontsize=10)
    axes[0].text(u0 + 4, max(v0 - 6, 12), 'ROI = x 0.35-1.0 m, y +-0.8 m', color='lime', fontsize=8)
    fig.suptitle('Only the ROI projection is warped / black-hatted / filtered (pitch corrected)', y=1.02)
    fig.tight_layout()
    save(fig, 'fig_roi_area.png')


def _map_crop(grid, pose, half=1.5):
    c0 = grid.shape[0] // 2
    cx, cy = int(round(pose[0] / vision.RES)) + c0, int(round(pose[1] / vision.RES)) + c0
    r = int(round(half / vision.RES))
    sub = grid[cy - r:cy + r, cx - r:cx + r]
    return sub.T, (pose[0] - half, pose[0] + half, pose[1] - half, pose[1] + half)


def fig_corner_map():
    new = np.load(OUT / 'snap_new.npz')
    pre = np.load(OUT / 'snap_prehill.npz')
    pose = new['pose']
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.2), sharex=True, sharey=True)
    for ax, snap, title in ((axes[0], pre, 'before hill deletion (view 0.45 m)'),
                            (axes[1], new, 'after (fixed 1.0 m; same as HEAD)')):
        img, ext = _map_crop(snap['grid'], pose)
        ax.imshow(img, origin='lower', extent=ext, cmap='gray', vmin=0, vmax=255, interpolation='nearest')
        th = pose[2]
        ax.annotate('', xy=(pose[0] + 0.5 * np.cos(th), pose[1] + 0.5 * np.sin(th)),
                    xytext=(pose[0], pose[1]),
                    arrowprops=dict(color='tab:red', width=2, headwidth=9))
        ax.plot(pose[0], pose[1], 'o', color='tab:red', ms=5)
        ax.set_title(title, fontsize=10)
        ax.set_xlabel('odom x [m]')
        ax.grid(alpha=0.25)
    axes[0].set_ylabel('odom y [m]')
    # shade the 4.8 s approach in a small time strip
    ax2 = fig.add_axes([0.13, 0.02, 0.76, 0.10])
    d = np.load(OUT / 'prehill_fwd_222546.npz')
    n = np.load(OUT / 'new_fwd_222546.npz')
    ax2.plot(d['t'], d['view'], color='0.45', ls=':', lw=1, label='before hill deletion')
    ax2.plot(n['t'], n['view'], color='tab:red', lw=1, label='after')
    ax2.axvline(121.19, color='k', ls=':', lw=1)
    ax2.axvspan(121.19 - 4.8, 121.19, color='gold', alpha=0.3)
    ax2.set_xlim(90, 200)
    ax2.set_ylim(0, 1.2)
    ax2.set_yticks([0, 1.0])
    ax2.set_xlabel('bag time [s] (first corner t = 121.19 s, shaded 4.8 s before it)', fontsize=8)
    ax2.grid(alpha=0.3)
    fig.suptitle('fwd_v4_222546 first-corner map: the earlier hill deletion removed the 0.45 m view', y=1.0)
    fig.tight_layout(rect=(0, 0.14, 1, 1))
    save(fig, 'fig_corner_map.png')


def fig_time():
    comp = json.load(open(OUT / 'compare.json'))
    names = [b for b in ('v4_221725', 'fwd_222546', 'rev_224028', 'fwd_230704', 'teleop_192753') if b in comp]
    x = np.arange(len(names))
    w = 0.2
    fig, ax = plt.subplots(figsize=(10, 4.2))
    for i, (metric, lab) in enumerate((('ms_mean', 'mean'), ('ms_p95', 'p95'))):
        old = [comp[b][f'{metric}_old'] for b in names]
        new = [comp[b][f'{metric}_new'] for b in names]
        ax.bar(x + (i * 2 - 1.5) * w, old, w, label=f'{lab} before', color='tab:blue', alpha=0.65)
        ax.bar(x + (i * 2 - 0.5) * w, new, w, label=f'{lab} after', color='tab:red', alpha=0.65)
        for xi, ov, nv in zip(x, old, new):
            ax.text(xi + (i * 2 - 1.5) * w, ov + 0.1, f'{ov:.2f}', ha='center', fontsize=6, rotation=90)
            ax.text(xi + (i * 2 - 0.5) * w, nv + 0.1, f'{nv:.2f}', ha='center', fontsize=6, rotation=90)
    ax.set_xticks(x)
    ax.set_xticklabels(names)
    ax.set_ylabel('perception time per frame [ms]')
    ax.set_title('PC single core (taskset -c 15): mean and p95 decrease on the 1.0 m-view bags')
    ax.legend(ncol=4, fontsize=8)
    ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    save(fig, 'fig_time.png')


if __name__ == '__main__':
    fig_view_series()
    fig_roi_area()
    fig_corner_map()
    fig_time()
