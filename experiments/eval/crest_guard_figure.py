import json, math, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
sys.path.insert(0, sys.argv[1])
from tolerant_log import load
from line_follower.line_map import LineMap, C0, RES
fm.fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
INK, MUTED, BLUE, ORANGE, SURF = '#0b0b0b', '#52514e', '#2a78d6', '#eb6834', '#fcfcfb'
V8 = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3)

def snap(run, at):
    res = json.loads((Path(run) / 'result.json').read_text())
    route = np.asarray(json.loads(Path(res['map']).read_text())['centerline'])[:, :2]
    _, d = load(Path(run) / 'perception_log'); idx = np.nonzero(d['used'])[0]
    lm = LineMap(**V8); last = None
    for i in idx:
        if d['travel'][i] > at: break
        lm.update((d['line'][i] * 255).astype(np.uint8), (d['valid'][i] * 255).astype(np.uint8), d['pose'][i]); last = i
    return lm, route, d['pose'][idx[idx <= last]], d['pose'][last], res

fig = plt.figure(figsize=(13, 5.2), facecolor=SURF)
gs = fig.add_gridspec(1, 3, width_ratios=[1, 1, 1.15], wspace=0.28)
for k, (run, title) in enumerate((('experiments/results/lead/fmk_tiles/A_tile_029', 'V8 (지금 기본값)'),
                                 ('experiments/results/lead/crest_tiles/C_tile_029', 'V8 + crest_guard'))):
    lm, route, path, p, res = snap(run, 2.95)
    ax = fig.add_subplot(gs[k]); ax.set_facecolor(SURF)
    h = 0.75; x0, y0 = p[0] - 0.45, p[1] - 0.55
    j0, i0, n = int(x0 / RES) + C0, int(y0 / RES) + C0, int(2 * h / RES)
    g = lm.grid[i0:i0 + n, j0:j0 + n] > 0
    ax.imshow(np.where(g, 0.1, 1.0), cmap='gray', vmin=0, vmax=1, origin='lower',
              extent=(x0, x0 + 2 * h, y0, y0 + 2 * h), interpolation='nearest')
    ax.plot(route[:, 0], route[:, 1], color=ORANGE, lw=1.5, alpha=0.9, label='실제 선 (정답)')
    ax.plot(path[:, 0], path[:, 1], color=BLUE, lw=2, label='로봇이 지나온 길')
    ax.annotate('', xy=(p[0] + 0.14 * math.cos(p[2]), p[1] + 0.14 * math.sin(p[2])), xytext=(p[0], p[1]),
                arrowprops=dict(arrowstyle='-|>', color=BLUE, lw=2))
    ax.set_xlim(x0, x0 + 2 * h); ax.set_ylim(y0, y0 + 2 * h); ax.set_aspect('equal')
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values(): s.set_color('#d6d5d0')
    ok = res['reason'] == 'finished'
    ax.set_title(title, color=INK, fontsize=13, loc='left')
    ax.text(0.02, 0.02, ('결과: 완주' if ok else f"결과: {res['progress_m']:.1f} m에서 선 이탈"), transform=ax.transAxes,
            color=INK, fontsize=10, bbox=dict(fc=SURF, ec='#d6d5d0'))
    if not ok:
        ax.annotate('경사로 꼭대기에서 그린\n가짜 직선', xy=(1.43, 3.12), xytext=(1.52, 2.62), color=INK, fontsize=10,
                    arrowprops=dict(arrowstyle='->', color=MUTED))
    if k == 0:
        fig.legend(*ax.get_legend_handles_labels(), loc='lower left', bbox_to_anchor=(0.12, -0.02), ncol=2, fontsize=10, frameon=False)
ax = fig.add_subplot(gs[2]); ax.set_facecolor(SURF)
labels = ['V8', 'V8 + crest_guard']; vals = [14, 25]
bars = ax.barh(labels, vals, color=[MUTED, BLUE], height=0.4)
for b, v in zip(bars, vals):
    ax.text(v + 0.4, b.get_y() + b.get_height() / 2, f'{v}/30', va='center', color=INK, fontsize=12)
ax.set_xlim(0, 30); ax.invert_yaxis()
ax.set_title('타일 맵 30개 완주 (같은 맵 짝 비교)', color=INK, fontsize=13, loc='left')
ax.set_xlabel('완주한 맵 수\ncrest_guard만 완주 12 · V8만 완주 1 · McNemar p = 0.0034', color=MUTED, fontsize=9.5)
ax.tick_params(colors=MUTED); ax.xaxis.grid(True, color='#e8e7e3'); ax.set_axisbelow(True)
for s in ('top', 'right'): ax.spines[s].set_visible(False)
for s in ('left', 'bottom'): ax.spines[s].set_color('#d6d5d0')
fig.suptitle('경사로 꼭대기 처리(crest_guard): 같은 지점(2.95 m)의 인지 지도와 완주율', x=0.02, ha='left', color=INK, fontsize=15)
fig.savefig(sys.argv[2], dpi=130, bbox_inches='tight', facecolor=SURF)
