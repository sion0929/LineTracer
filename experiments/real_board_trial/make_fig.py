#!/usr/bin/env python3
"""PR figure: one real frame per bag with the line mask of the default rule, preset A (1.0 m) and preset A at 0.8 m
(measured camera model), plus the per-frame perception time from out/{branch,a,a08}.json.
    PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/make_fig.py
"""
import json
import os
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
os.environ.setdefault('LF_CAMERA_CALIB', str(ROOT / 'src/line_follower/config/calib_real_1204.yaml'))
os.environ.setdefault('LF_X_NEAR', '0.350')

import cv2  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from PIL import Image  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402

import line_follower.node_core as node_core  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402

plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
SCENES = [('teleop_20261204T192753', 84.2), ('cam_20261204T182612', 150.0), ('20261204T091531_61cbb0d3', 3.0)]
CFG = ROOT / 'src/line_follower/config'


def params(presets):
    node_core.ParameterDescriptor = lambda *a, **k: None
    node_core.FloatingPointRange = lambda *a, **k: None
    vals = {}

    class _D:
        def declare_parameter(self, n, d=None, *a):
            vals[n] = d
    node_core.declare_follower_parameters(_D())
    for f in [CFG / 'robot.yaml', *presets]:
        vals.update(yaml.safe_load(open(f, encoding='utf-8'))['follower_node']['ros__parameters'])
    return vals


class Node:
    def __init__(self, v):
        self.values = v

    def has_parameter(self, k):
        return k in self.values

    def get_parameter(self, k):
        return SimpleNamespace(value=self.values[k])

    def get_logger(self):
        return SimpleNamespace(info=print, warning=print)


def frame(bag, t_s):
    with AnyReader([HERE / 'in' / 'bags' / bag]) as r:
        cam = [c for c in r.connections if c.topic == '/camera/image_raw'][0]
        for _, t, raw in r.messages(connections=[cam]):
            if (t - r.start_time) * 1e-9 >= t_s:
                m = r.deserialize(raw, cam.msgtype)
                img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else img.copy()
                return cv2.resize(bgr, (vision.W, vision.H))


def main():
    conds = [('기본 (main과 같음)', []), ('A: 걸러내기, 1.0 m', [CFG / 'real_board_a.yaml']),
             ('A + 0.8 m', [CFG / 'real_board_a.yaml', CFG / 'real_board_a_x08.yaml'])]
    plugs = []
    for name, pre in conds:
        v = params(pre)
        plugs.append((name, make_perception(v['perception'], Node(v)), min(1.3, float(v['x_far_flat']))))
    fig, ax = plt.subplots(len(SCENES) + 1, 4, figsize=(13, 3.1 * len(SCENES) + 3.2),
                           gridspec_kw=dict(height_ratios=[1] * len(SCENES) + [0.9]))
    for i, (bag, ts) in enumerate(SCENES):
        bgr = vision.undistort(frame(bag, ts))
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        ax[i, 0].imshow(cv2.cvtColor(bgr[int(vision.H * 0.62):], cv2.COLOR_BGR2RGB))   # ground part only (no people)
        ax[i, 0].set_title(f'{bag.split("_")[0]} {ts:.1f} s 카메라 바닥 부분', fontsize=9)
        bev, _ = vision.bev_warp(bgr, vision.MOUNT_PITCH, vision.X_FAR)
        for j, (name, plug, xf) in enumerate(plugs):
            o = plug.process(bgr, gray, vision.MOUNT_PITCH, xf)
            show = cv2.cvtColor(bev, cv2.COLOR_BGR2RGB) // 2
            show[o.line > 0] = (255, 40, 40)
            n, _, st, _ = cv2.connectedComponentsWithStats(((o.line > 0) & (o.valid > 0)).astype(np.uint8), 8)
            ax[i, j + 1].imshow(show)
            ax[i, j + 1].set_title(f'{name}: 조각 {int((st[1:, 4] >= 16).sum())}', fontsize=9)
    for a in ax[:-1].ravel():
        a.set_xticks([]); a.set_yticks([])
    gs = ax[-1, 0].get_gridspec()
    for a in ax[-1]:
        a.remove()
    axb = fig.add_subplot(gs[-1, :])
    res = {k: json.load(open(HERE / 'out' / f'{k}.json'))['bags'] for k in ('branch', 'a', 'a08')}
    bags = list(res['branch'])
    x = np.arange(len(bags))
    for k, (lab, off) in enumerate([('기본', -0.27), ('A 1.0 m', 0), ('A 0.8 m', 0.27)]):
        r = res[('branch', 'a', 'a08')[k]]
        axb.bar(x + off, [r[b]['ms_mean'] for b in bags], 0.27, label=f'{lab} 평균')
        axb.scatter(x + off, [r[b]['ms_p95'] for b in bags], color='k', marker='_', s=200, zorder=3,
                    label='p95' if k == 0 else None)
    axb.axhline(33, color='r', ls='--', lw=1)
    axb.text(len(bags) - 0.5, 31, 'Jetson 목표 33 ms', color='r', ha='right', fontsize=8)
    axb.set_xticks(x, [b.split('_')[0] for b in bags])
    axb.set_ylabel('인지 1프레임 ms (PC)')
    axb.legend(fontsize=8, ncol=4)
    fig.suptitle('실물 판 시험용 인지: 빨강 = 선 마스크(BEV). 실측 카메라 모델. 단일 구현, 미확인', fontsize=11)
    fig.tight_layout()
    out = HERE / 'out' / 'real_board_a.png'
    fig.savefig(out, dpi=90)
    Image.open(out).convert('RGB').save(HERE / 'real_board_a_small.jpg', quality=78)
    print(out, os.path.getsize(HERE / 'real_board_a_small.jpg'))


if __name__ == '__main__':
    main()
