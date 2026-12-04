#!/usr/bin/env python3
"""H2 review figures + paired stats from the three replay JSONs."""
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out'
FIGS = HERE / 'figs'
FIGS.mkdir(exist_ok=True)

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
if Path(FONT).is_file():
    matplotlib.rcParams['font.family'] = font_manager.FontProperties(fname=FONT).get_name()
matplotlib.rcParams['axes.unicode_minus'] = False

BAGS = ['20261204T091531_61cbb0d3', '20261204T102336_f3d4fa4d',
        'teleop_20261204T192753', 'cam_20261204T182612']
SHORT = {'20261204T091531_61cbb0d3': 'bag 091531 (자율)',
         '20261204T102336_f3d4fa4d': 'bag 102336 (자율)',
         'teleop_20261204T192753': 'bag teleop (조종)',
         'cam_20261204T182612': 'bag cam (조종)'}
CONDS = [('old_default', '삭제 전 기본', '#1f4e79', '-'),
         ('new_default', '삭제 후 기본', '#e69138', '--'),
         ('new_rest', '삭제 후 + 피치보정 끔(rest)', '#38761d', ':')]


def load():
    d = {}
    for key, _, _, _ in CONDS:
        d[key] = json.loads((OUT / f'{key}.json').read_text())['bags']
    return d


def paired(old, new):
    """Per-frame view comparison aligned by rounded timestamp."""
    a = {round(x['t'], 3): x for x in old['frames_rec']}
    b = {round(x['t'], 3): x for x in new['frames_rec']}
    common = sorted(set(a) & set(b))
    dv = [abs(a[t]['view'] - b[t]['view']) for t in common]
    return len(common), (max(dv) if dv else 0.0), sum(1 for v in dv if v > 1e-6)


def fig_view(data):
    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=False)
    for ax, bag in zip(axes.ravel(), BAGS):
        for key, label, color, ls in CONDS:
            rec = data[key][bag]['frames_rec']
            ax.plot([x['t'] for x in rec], [x['view'] for x in rec],
                    color=color, ls=ls, lw=1.6 if key == 'old_default' else 1.0, label=label)
        r = data['old_default'][bag]
        ax.axhline(0.5, color='#999999', lw=0.8, ls='-.')
        ax.text(0.01, 0.52, 'x_far_unsteady 0.50 m (삭제 전 흔들림 시야)', fontsize=7, color='#666666')
        ax.set_ylim(0.0, 1.4)
        ax.set_title(f"{SHORT[bag]} — hill-active {r['hill_active']}/{r['frames']}, "
                     f"max|피치| {r['max_abs_pitch']:.2f}°, max rock {r['max_rock']:.3f} rad/s",
                     fontsize=9)
        ax.set_xlabel('bag 시작부터 시간 [s]', fontsize=8)
        ax.set_ylabel('유효 시야 (valid 최대 거리) [m]', fontsize=8)
        ax.grid(alpha=0.25)
        ax.legend(fontsize=7, loc='lower right')
    fig.suptitle('H2 재측정: use 구간 전체에서 유효 시야 (삭제 전/후/피치보정 끔)', fontsize=12)
    fig.tight_layout()
    p = FIGS / 'fig_view_use_segments.png'
    fig.savefig(p, dpi=110)
    plt.close(fig)
    return p


def fig_metrics(data):
    keys = [c[0] for c in CONDS]
    labels = [c[1] for c in CONDS]
    colors = [c[2] for c in CONDS]
    x = np.arange(len(BAGS))
    w = 0.26
    panels = [('map.cells', '지도 선 칸 수', None),
              ('map.isolated', '고립 조각 (≤8칸)', None),
              ('tape_median_cm', '테이프 BEV 폭 중앙값 [cm]', (0, 3.2)),
              ('ms_mean', '프레임 처리 시간 평균 [ms]', None)]
    fig, axes = plt.subplots(1, 4, figsize=(16, 4.2))
    for ax, (path, title, ylim) in zip(axes, panels):
        for i, key in enumerate(keys):
            vals = []
            for bag in BAGS:
                v = data[key][bag]
                for part in path.split('.'):
                    v = v[part]
                vals.append(v)
            ax.bar(x + (i - 1) * w, vals, w, label=labels[i], color=colors[i])
        ax.set_xticks(x)
        ax.set_xticklabels([SHORT[b].replace(' (', '\n(') for b in BAGS], fontsize=6.5)
        ax.set_title(title, fontsize=9)
        if ylim:
            ax.set_ylim(*ylim)
        ax.grid(alpha=0.25, axis='y')
    axes[0].legend(fontsize=7)
    fig.suptitle('H2 재측정: 조건별 지도·테이프·처리 시간 (use 구간 전체)', fontsize=12)
    fig.tight_layout()
    p = FIGS / 'fig_metrics_use_segments.png'
    fig.savefig(p, dpi=110)
    plt.close(fig)
    return p


def small_jpg(png):
    from PIL import Image
    im = Image.open(png).convert('RGB')
    im.thumbnail((1500, 1500))
    jpg = png.with_name(png.stem + '_small.jpg')
    im.save(jpg, quality=78, optimize=True)
    return jpg


def main():
    data = load()
    summary = {'per_bag': {}, 'paired_old_vs_new': {}}
    for bag in BAGS:
        s = {}
        for key, label, _, _ in CONDS:
            r = data[key][bag]
            s[label] = {k: r[k] for k in
                        ('frames', 'hill_active', 'hill_active_frac', 'view_shrink',
                         'max_abs_pitch', 'max_rock', 'rocking_frames', 'max_elev',
                         'tape_median_cm', 'ms_mean', 'ms_p95')}
            s[label]['map'] = r['map']
        summary['per_bag'][bag] = s
        common, maxdiff, ndiff = paired(data['old_default'][bag], data['new_default'][bag])
        summary['paired_old_vs_new'][bag] = dict(common_frames=common, view_max_abs_diff=maxdiff,
                                                 view_diff_frames=ndiff)
    (OUT / 'metrics.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1))
    for png in (fig_view(data), fig_metrics(data)):
        print(png, small_jpg(png))
    print(json.dumps(summary['paired_old_vs_new'], ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
