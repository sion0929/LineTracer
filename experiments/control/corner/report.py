#!/usr/bin/env python3
"""Corner-speed report: final.json + seed-0 traces -> one self-contained HTML page (inline SVG, no images)
and a PNG of zoomed corners.

  python3 experiments/control/corner/report.py P6_04 ~/lf_ctrl_corner/results/final OUT_DIR
"""
import html
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from track import DATA, load  # noqa: E402

SHOW = ['base (P6_04)', '1 pivot sharp only', '2 a_lat 0.12 + seg']
NAMES = {
    'base (P6_04)': '기준 P6_04',
    '1 pivot all corners': '① pivot · 모든 코너',
    '1 pivot sharp only': '① pivot · 날카로운 코너만',
    '2 a_lat 0.10': '② a_lat 0.10',
    '2 a_lat 0.12': '② a_lat 0.12',
    '2 a_lat 0.15': '② a_lat 0.15',
    '2 a_lat 0.12 + seg': '② a_lat 0.12 + seg',
    '2 a_lat 0.15 + seg': '② a_lat 0.15 + seg',
}
COL = ['var(--chart-1,#257de0)', 'var(--chart-2,#f47230)', 'var(--chart-3,#00b894)']


def corners_of(gt, lo=60, hi=130):
    P = gt
    n, m = len(P), 8
    h = np.array([math.atan2(P[min(n - 1, i + m), 1] - P[i, 1], P[min(n - 1, i + m), 0] - P[i, 0]) for i in range(n)])
    turn = np.array([((h[i] - h[max(0, i - m)] + np.pi) % (2 * np.pi)) - np.pi for i in range(n)])
    out, i = [], 0
    while i < n:
        if abs(turn[i]) > math.radians(25):
            j = i
            while j < n and abs(turn[j]) > math.radians(10):
                j += 1
            tot = ((h[min(n - 1, j + 5)] - h[max(0, i - m - 5)] + np.pi) % (2 * np.pi)) - np.pi
            out.append((i * 0.01, j * 0.01, math.degrees(tot)))
            i = j + 10
        else:
            i += 1
    return [c for c in out if lo <= abs(c[2]) <= hi or abs(c[2]) > 150]


def time_at(tr, s_q):
    s = np.maximum.accumulate(tr[:, 8])
    return np.interp(s_q, s, tr[:, 0] - tr[0, 0])


def esc(x):
    return html.escape(str(x))


def line_chart(series, fs):
    """v vs s, inline SVG + hover crosshair. series: [(name, colour, s[], v[])]."""
    W, H, l, r, t, b = 960, 300, 46, 12, 12, 34
    xs = lambda s: l + (W - l - r) * s / fs
    ys = lambda v: t + (H - t - b) * (1 - v / 0.28)
    g = [f'<svg viewBox="0 0 {W} {H}" class="chart" role="img" aria-label="track position vs commanded speed">']
    for v in (0.0, 0.05, 0.10, 0.15, 0.20, 0.25):
        g.append(f'<line x1="{l}" x2="{W - r}" y1="{ys(v):.1f}" y2="{ys(v):.1f}" class="grid"/>'
                 f'<text x="{l - 6}" y="{ys(v) + 4:.1f}" class="tick" text-anchor="end">{v:.2f}</text>')
    for s in range(0, int(fs) + 1, 2):
        g.append(f'<text x="{xs(s):.1f}" y="{H - 14}" class="tick" text-anchor="middle">{s}</text>')
    g.append(f'<text x="{(l + W - r) / 2}" y="{H - 1}" class="axis" text-anchor="middle">정답선 위치 s [m]</text>')
    for name, col, s, v in series:
        pts = ' '.join(f'{xs(a):.1f},{ys(b):.1f}' for a, b in zip(s, v))
        g.append(f'<polyline points="{pts}" fill="none" stroke="{col}" stroke-width="1.6" stroke-linejoin="round"/>')
    g.append(f'<line id="xh" x1="0" x2="0" y1="{t}" y2="{H - b}" class="xh" visibility="hidden"/>')
    g.append(f'<rect x="{l}" y="{t}" width="{W - l - r}" height="{H - t - b}" fill="transparent" id="hit"/>')
    g.append('</svg>')
    data = {'fs': fs, 'l': l, 'r': r, 'W': W,
            'series': [{'name': n, 'col': c, 's': [round(x, 3) for x in s], 'v': [round(y, 3) for y in v]}
                       for n, c, s, v in series]}
    return '\n'.join(g), data


def bars_corners(rows):
    """Per-corner time, grouped bars: rows [(label, [t per config])]."""
    W, H, l, r, t, b = 960, 260, 40, 10, 14, 46
    n = len(rows)
    k = len(rows[0][1])
    vmax = max(max(x) for _, x in rows) * 1.1
    gw = (W - l - r) / n
    bw = min(16, (gw - 10) / k)
    ys = lambda v: t + (H - t - b) * (1 - v / vmax)
    g = [f'<svg viewBox="0 0 {W} {H}" class="chart" role="img" aria-label="time per corner">']
    step = 1 if vmax < 8 else 2
    for v in np.arange(0, vmax, step):
        g.append(f'<line x1="{l}" x2="{W - r}" y1="{ys(v):.1f}" y2="{ys(v):.1f}" class="grid"/>'
                 f'<text x="{l - 6}" y="{ys(v) + 4:.1f}" class="tick" text-anchor="end">{v:.0f}</text>')
    for i, (lab, vals) in enumerate(rows):
        x0 = l + i * gw + (gw - k * bw - (k - 1) * 2) / 2
        for j, v in enumerate(vals):
            x = x0 + j * (bw + 2)
            y = ys(v)
            hgt = ys(0) - y
            g.append(f'<path d="M{x:.1f},{ys(0):.1f} v{-hgt + 3:.1f} q0,-3 3,-3 h{bw - 6:.1f} q3,0 3,3 v{hgt - 3:.1f} z" '
                     f'fill="{COL[j]}" class="bar" data-tip="{esc(lab)} · {esc(NAMES[SHOW[j]])}: {v:.1f} s"/>')
        g.append(f'<text x="{l + i * gw + gw / 2:.1f}" y="{H - 28}" class="tick" text-anchor="middle">{esc(lab.split(" ")[0])}</text>'
                 f'<text x="{l + i * gw + gw / 2:.1f}" y="{H - 16}" class="tick" text-anchor="middle">{esc(" ".join(lab.split(" ")[1:]))}</text>')
    g.append(f'<text x="{l - 30}" y="{t + 4}" class="tick">[s]</text></svg>')
    return '\n'.join(g)


def main():
    name, res_dir, out_dir = sys.argv[1], Path(sys.argv[2]).expanduser(), Path(sys.argv[3]).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    d = json.load(open(res_dir / 'final.json'))
    tr = np.load(res_dir / 'traces_seed0.npz')
    run, gt, fs = load(name)
    summ = d['summary']
    by = {(s['mode'], s['label']): s for s in summ}
    base_b = by[('bag', 'base (P6_04)')]
    best_b = by[('bag', '2 a_lat 0.12 + seg')]
    piv_b = by[('bag', '1 pivot sharp only')]

    # v vs s (bag mode, seed 0), 2 cm bins
    series = []
    for j, lab in enumerate(SHOW):
        T = tr[f'bag__{lab}']
        s = np.maximum.accumulate(T[:, 8])
        q = np.arange(0.0, fs, 0.02)
        v = np.interp(q, s, T[:, 6])
        series.append((NAMES[lab], COL[j], q.tolist(), v.tolist()))
    svg_v, vdata = line_chart(series, fs)

    # time per corner zone
    cs = [c for c in corners_of(gt) if c[0] < fs - 0.1]     # not the finish T bar
    zones = []                       # no double counting: neighbours split at the midpoint between them
    for k, (c0, c1, deg) in enumerate(cs):
        lo = c0 - 0.35 if k == 0 else max(c0 - 0.35, 0.5 * (cs[k - 1][1] + c0))
        hi = c1 + 0.30 if k + 1 == len(cs) else min(c1 + 0.30, 0.5 * (c1 + cs[k + 1][0]))
        zones.append((max(0.0, lo), min(fs, hi), c0, deg))
    rows = []
    for a, b, c0, deg in zones:
        vals = []
        for lab in SHOW:
            T = tr[f'bag__{lab}']
            ta, tb = time_at(T, [a, b])
            vals.append(float(tb - ta))
        kind = 'U턴(루프)' if abs(deg) > 150 else ('우' if deg < 0 else '좌')
        rows.append((f's={c0:.1f}m {kind}{abs(deg):.0f}°', vals))
    svg_c = bars_corners(rows)
    saved = sum(r[1][0] - r[1][2] for r in rows)
    lap_saved = base_b['lap_mean'] - best_b['lap_mean']

    # table
    trs = []
    for lab in NAMES:
        cells = []
        for mode in ('bag', 'gt'):
            s = by[(mode, lab)]
            b0 = by[(mode, 'base (P6_04)')]
            dl = s['lap_mean'] - b0['lap_mean']
            frac = s['lap_mean'] / 110.0
            cells.append(
                f'<td class="num"><div class="lapbar"><span style="width:{frac * 100:.0f}%"></span></div>'
                f'{s["lap_mean"]:.1f}<small> ±{s["lap_sd"]:.1f}</small></td>'
                f'<td class="num">{"" if lab.startswith("base") else f"{dl:+.1f}"}</td>'
                f'<td class="num">{s["lat_mean"]:.2f}</td><td class="num">{s["lat_max"]:.1f}</td>'
                f'<td class="num">{s["sec_over2"]}/{s["sec_n"]}{"" if lab.startswith("base") else f" <small>p={s["sec_over2_p"]:.2f}</small>"}</td>')
        hl = ' class="hl"' if lab == '2 a_lat 0.12 + seg' else ''
        trs.append(f'<tr{hl}><th>{esc(NAMES[lab])}</th>{"".join(cells)}</tr>')

    css = """
    .r{font-family:var(--font-sans,system-ui,sans-serif);color:var(--foreground,#171717);font-size:14px;line-height:1.5}
    .r h2{font-size:17px;margin:22px 0 6px}.r h3{font-size:14px;margin:16px 0 4px}
    .r p{margin:4px 0 8px;color:var(--foreground,#171717)}.mut{color:var(--muted-foreground,#666)}
    .tiles{display:flex;gap:10px;flex-wrap:wrap;margin:8px 0 4px}
    .tile{flex:1 1 170px;padding:12px 14px;border:1px solid var(--border,#e5e5e5);border-radius:var(--radius,8px);background:var(--card,#fff)}
    .tile .k{font-size:12px;color:var(--muted-foreground,#666)}.tile .v{font-size:24px;font-weight:600;font-variant-numeric:tabular-nums}
    .tile .s{font-size:12px;color:var(--muted-foreground,#666)}
    table{border-collapse:collapse;width:100%;font-size:13px;font-variant-numeric:tabular-nums}
    th,td{padding:5px 6px;border-bottom:1px solid var(--border,#e5e5e5);text-align:left;white-space:nowrap}
    td.num{text-align:right}thead th{font-weight:500;color:var(--muted-foreground,#666);font-size:12px}
    tr.hl th,tr.hl td{background:var(--muted,#f5f5f5);font-weight:600}
    small{color:var(--muted-foreground,#666);font-weight:400}
    .lapbar{display:inline-block;width:60px;height:6px;margin-right:6px;background:var(--muted,#f0f0f0);border-radius:3px;vertical-align:middle}
    .lapbar span{display:block;height:6px;background:var(--muted-foreground,#888);border-radius:3px}
    .chart{width:100%;height:auto;display:block}
    .chart .grid{stroke:var(--border,#e5e5e5);stroke-width:1}.chart .tick{fill:var(--muted-foreground,#666);font-size:11px}
    .chart .axis{fill:var(--muted-foreground,#666);font-size:12px}.chart .xh{stroke:var(--muted-foreground,#888);stroke-dasharray:3 3}
    .legend{display:flex;gap:16px;flex-wrap:wrap;font-size:12px;margin:2px 0 4px}
    .legend i{display:inline-block;width:14px;height:3px;border-radius:2px;margin-right:6px;vertical-align:middle}
    .tip{position:fixed;pointer-events:none;background:var(--popover,#fff);color:var(--popover-foreground,#171717);
         border:1px solid var(--border,#ddd);border-radius:6px;padding:6px 8px;font-size:12px;display:none;z-index:9;
         font-variant-numeric:tabular-nums;box-shadow:0 2px 8px rgba(0,0,0,.12)}
    .wrap{overflow-x:auto}.note{font-size:12px;color:var(--muted-foreground,#666)}
    ul{margin:4px 0 8px 18px;padding:0}li{margin:2px 0}
    """
    legend = ''.join(f'<span><i style="background:{c}"></i>{esc(NAMES[l])}</span>' for l, c in zip(SHOW, COL))
    page = f"""<!doctype html><html><head><meta charset="utf-8"><style>{css}</style></head><body><div class="r">
<div class="tiles">
 <div class="tile"><div class="k">랩 시간 (시뮬, bag 경로, 시드 10)</div><div class="v">{base_b['lap_mean']:.1f} → {best_b['lap_mean']:.1f} s</div><div class="s">② a_lat 0.12 + seg · −{lap_saved:.1f} s (−{lap_saved / base_b['lap_mean'] * 100:.0f}%)</div></div>
 <div class="tile"><div class="k">2 cm 넘는 구간 (14구간 × 10회)</div><div class="v">{base_b['sec_over2']} → {best_b['sec_over2']} / {best_b['sec_n']}</div><div class="s">정답선 경로 모드도 0/140</div></div>
 <div class="tile"><div class="k">차축 평균 오차</div><div class="v">{base_b['lat_mean']:.2f} → {best_b['lat_mean']:.2f} cm</div><div class="s">최대 {base_b['lat_max']:.1f} → {best_b['lat_max']:.1f} cm</div></div>
 <div class="tile"><div class="k">① pivot 최선 (날카로운 코너만)</div><div class="v">{piv_b['lap_mean']:.1f} s</div><div class="s">나머지 코너 a_lat 0.15 포함. pivot 자체는 +1.6 s, 2 cm 초과 1→{piv_b['sec_over2']}</div></div>
</div>
<h2>코너를 지나는 속도 (시드 0, bag 경로)</h2>
<div class="legend">{legend}</div>
<div class="wrap" id="vwrap">{svg_v}</div>
<p class="note">명령 속도 v. 기준은 코너마다 0.06 m/s 근처까지 떨어진다. ②는 바퀴 속도 상한(|v|+0.1435|w| ≤ 0.26)이 허용하는 만큼 코너 속도를 올리고 직진의 헛감속(seg)을 없앤다.</p>
<h2>코너별 소요 시간 (코너 앞 0.35 m ~ 뒤 0.30 m)</h2>
<div class="legend">{legend}</div>
<div class="wrap">{svg_c}</div>
<p class="note">이 {len(rows)}개 코너 구간에서 ②가 줄인 시간 합 {saved:.1f} s (랩 전체 감소 {lap_saved:.1f} s 중). 막대에 마우스를 올리면 값이 보인다.</p>
<h2>설정별 결과 (시드 10회씩, 같은 시드로 짝지음)</h2>
<div class="wrap"><table><thead>
<tr><th></th><th colspan="5">bag 경로 모드 (실제 판단 경로 재사용, 검증됨)</th><th colspan="5">정답선 경로 모드 (깨끗한 경로 + 1 cm 잡음)</th></tr>
<tr><th>설정</th><th>랩 [s]</th><th>Δ</th><th>평균 [cm]</th><th>최대 [cm]</th><th>&gt;2 cm 구간</th><th>랩 [s]</th><th>Δ</th><th>평균 [cm]</th><th>최대 [cm]</th><th>&gt;2 cm 구간</th></tr>
</thead><tbody>{''.join(trs)}</tbody></table></div>
<p class="note">오차 = 차축 중심과 정답선의 거리 (sections.py와 같은 기준점). p = 기준 대비 Fisher 정확 검정. 160회 모두 완주.</p>
</div><div class="tip" id="tip"></div>
<script>
const D = {json.dumps(vdata)};
const tip = document.getElementById('tip');
const svg = document.querySelector('#vwrap svg'), hit = document.getElementById('hit'), xh = document.getElementById('xh');
hit.addEventListener('mousemove', e => {{
  const pt = svg.createSVGPoint(); pt.x = e.clientX; pt.y = e.clientY;
  const p = pt.matrixTransform(svg.getScreenCTM().inverse());
  const s = (p.x - D.l) / (D.W - D.l - D.r) * D.fs; if (s < 0 || s > D.fs) return;
  xh.setAttribute('x1', p.x); xh.setAttribute('x2', p.x); xh.setAttribute('visibility', 'visible');
  const i = Math.max(0, Math.min(D.series[0].s.length - 1, Math.round(s / 0.02)));
  tip.innerHTML = '<b>s = ' + s.toFixed(2) + ' m</b><br>' + D.series.map(q => '<span style="display:inline-block;width:10px;height:3px;background:' + q.col + ';vertical-align:middle;margin-right:5px"></span>' + q.name + ': ' + q.v[i].toFixed(3) + ' m/s').join('<br>');
  tip.style.display = 'block'; tip.style.left = (e.clientX + 14) + 'px'; tip.style.top = (e.clientY + 10) + 'px';
}});
hit.addEventListener('mouseleave', () => {{ tip.style.display = 'none'; xh.setAttribute('visibility', 'hidden'); }});
document.querySelectorAll('.bar').forEach(b => {{
  b.addEventListener('mousemove', e => {{ tip.textContent = b.dataset.tip; tip.style.display = 'block'; tip.style.left = (e.clientX + 14) + 'px'; tip.style.top = (e.clientY + 10) + 'px'; }});
  b.addEventListener('mouseleave', () => tip.style.display = 'none');
}});
</script></body></html>"""
    (out_dir / 'corner_report.html').write_text(page)
    print('wrote', out_dir / 'corner_report.html', f'{len(page) / 1024:.0f} KB', 'corners', len(rows), 'saved', round(saved, 1))

    # zoomed corners PNG (base, pivot, best) + reference line
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    have = {f.name for f in font_manager.fontManager.ttflist}
    plt.rcParams['font.family'] = [f for f in ('NanumGothic', 'NanumSquareRound', 'Noto Sans CJK JP', 'DejaVu Sans') if f in have]
    plt.rcParams['axes.unicode_minus'] = False
    from gt_path import global_map
    line, free, (X0, Y0, res) = global_map(run)
    p = line / np.maximum(1, line + free)
    mask = (p >= 0.35) & (line >= 2)
    s_gt = np.r_[0.0, np.cumsum(np.hypot(*np.diff(gt, axis=0).T))]
    sel = [c for c in cs][:12]
    cols = ['#257de0', '#f47230', '#00b894']
    fig, axs = plt.subplots(3, 4, figsize=(16, 12.5))
    for ax, (c0, c1, deg) in zip(axs.ravel(), sel):
        cx, cy = np.interp(0.5 * (c0 + c1), s_gt, gt[:, 0]), np.interp(0.5 * (c0 + c1), s_gt, gt[:, 1])
        ax.imshow(mask, origin='lower', extent=[X0, X0 + mask.shape[1] * res, Y0, Y0 + mask.shape[0] * res],
                  cmap='Greys', alpha=0.25)
        ax.plot(gt[:, 0], gt[:, 1], '-', color='#333333', lw=3, alpha=0.35, label='정답선 (bag 지도)')
        for lab, c in zip(SHOW, cols):
            T = tr[f'bag__{lab}']
            ax.plot(T[:, 1], T[:, 2], '-', color=c, lw=1.4, label=NAMES[lab])
        ax.set_xlim(cx - 0.25, cx + 0.25)
        ax.set_ylim(cy - 0.25, cy + 0.25)
        ax.set_aspect('equal')
        ax.set_title(f's = {c0:.2f} m, {deg:+.0f}°', fontsize=11)
        ax.tick_params(labelsize=8)
        ax.grid(alpha=0.25)
    for ax in axs.ravel()[len(sel):]:
        ax.axis('off')
    axs.ravel()[0].legend(fontsize=8, loc='lower left')
    plt.tight_layout()
    plt.savefig(out_dir / 'corner_zoom.png', dpi=60)
    print('wrote', out_dir / 'corner_zoom.png')


if __name__ == '__main__':
    main()
