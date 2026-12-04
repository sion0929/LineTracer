#!/usr/bin/env python3
"""Figure for the PR update: per-stage time (1 core), lite mask agreement, fork_deadend choice.

    python3 experiments/real_board_trial/make_fig_weight.py \
      --stage experiments/real_board_trial/stage_times.json \
      --cmp experiments/real_board_trial/out/compare_masks.json \
      --fork experiments/real_board_trial/fork_replay.json \
      --out experiments/real_board_trial/real_board_weight.png
"""
import argparse
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

STAGES = ['blackhat', 'thin', 'fragment', 'board', 'map']
COLORS = ['#4C78A8', '#B0B0B0', '#F58518', '#54A24B', '#9D755D']
MODES = [('before', 'study loops\nfull BEV'), ('noroi', 'branch\nROI off'),
         ('A', 'A\n(ROI on)'), ('lite', 'lite\nboard 1/3')]
BAGS = [('20261204T091531_61cbb0d3', '091531'), ('20261204T102336_f3d4fa4d', '102336'),
        ('teleop_20261204T192753', 'teleop'), ('cam_20261204T182612', 'cam')]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stage', required=True)
    ap.add_argument('--cmp', required=True)
    ap.add_argument('--fork', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    st = json.load(open(a.stage))
    cm = json.load(open(a.cmp))
    fk = json.load(open(a.fork))
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.9), gridspec_kw=dict(width_ratios=[1.3, 1, 0.9]))

    modes = [(k, n) for k, n in MODES if k in st]
    x = range(len(modes))
    bottom = [0.0] * len(modes)
    for s, c in zip(STAGES, COLORS):
        v = [st[k][s][0] for k, _ in modes]
        ax[0].bar(x, v, bottom=bottom, color=c, label=s, width=0.6)
        bottom = [b + w for b, w in zip(bottom, v)]
    for i, (k, _) in enumerate(modes):
        ax[0].text(i, bottom[i] + 0.1, f"{st[k]['total'][0]:.2f}\np95 {st[k]['total'][1]:.2f}",
                   ha='center', va='bottom', fontsize=8)
    ax[0].set_xticks(list(x), [n for _, n in modes], fontsize=8)
    ax[0].set_ylabel('ms / frame (PC, 1 core, mean)')
    ax[0].set_ylim(0, max(bottom) * 1.35)
    ax[0].legend(fontsize=7, ncol=3, loc='upper right')
    ax[0].set_title('Perception stage time, real bags (600 frames)', fontsize=9)

    names = [n for _, n in BAGS]
    roi = [cm[b]['a']['same_frac'] * 100 for b, _ in BAGS]
    lite = [cm[b]['lite']['same_frac'] * 100 for b, _ in BAGS]
    xi = range(len(names))
    ax[1].bar([i - 0.2 for i in xi], roi, 0.4, color='#4C78A8', label='A (ROI on)')
    ax[1].bar([i + 0.2 for i in xi], lite, 0.4, color='#54A24B', label='lite')
    for i, b in enumerate(BAGS):
        ax[1].text(i + 0.2, lite[i] + 0.5, f"IoU {cm[b[0]]['lite']['iou']:.3f}", ha='center',
                   fontsize=7, rotation=90, va='bottom')
    ax[1].set_xticks(list(xi), names, fontsize=8)
    ax[1].set_ylim(70, 118)
    ax[1].set_ylabel('frames with the same mask as ROI off [%]')
    ax[1].legend(fontsize=7, loc='upper center', ncol=2)
    ax[1].set_title('Final mask vs A without ROI (same frames)', fontsize=9)

    labels = ['A→B', 'B→A']
    base = [fk['real']['base'][d][0] for d in ('AB', 'BA')]
    fd = [fk['real']['fork_deadend'][d][0] for d in ('AB', 'BA')]
    n = [fk['real']['base'][d][1] for d in ('AB', 'BA')]
    ax[2].bar([0 - 0.2, 1 - 0.2], base, 0.4, color='#B0B0B0', label='judge (V4)')
    ax[2].bar([0 + 0.2, 1 + 0.2], fd, 0.4, color='#E45756', label='+ fork_deadend')
    for i in range(2):
        ax[2].text(i - 0.2, base[i] + 0.15, f'{base[i]}/{n[i]}', ha='center', fontsize=8)
        ax[2].text(i + 0.2, fd[i] + 0.15, f'{fd[i]}/{n[i]}', ha='center', fontsize=8)
    ax[2].set_xticks([0, 1], labels)
    ax[2].set_ylim(0, 10)
    ax[2].set_ylabel('runs choosing the turn at the exit fork')
    ax[2].legend(fontsize=7, loc='upper left')
    ax[2].set_title('official_real replay (open loop)', fontsize=9)
    fig.tight_layout()
    fig.savefig(a.out, dpi=90)


if __name__ == '__main__':
    main()
