#!/usr/bin/env python3
"""Corner-speed tuner (tkinter): set control parameters, run the bag-validated lap simulator, compare with
the P6_04 baseline, save the changed keys as an opt-in overlay yaml.

  source /opt/ros/jazzy/setup.bash
  python3 experiments/control/corner/gui.py [--run P6_04]
  python3 experiments/control/corner/gui.py --smoke out.png      # no window: one run, figure to PNG

Needs the prepared run in ~/lf_ctrl_corner/data (bagio.py + gt_path.py, see README.md).
The simulator drives the package's own control code (ctrl_host.py); the reference line is used only to
make paths and to grade (rule R1).
"""
import argparse
import sys
import threading
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from batch import run_jobs  # noqa: E402
from ctrl_host import MockNode, P6_04_OVERLAYS  # noqa: E402
from track import DATA, load  # noqa: E402

# (key, kind, help) - kind: float | choice list
PARAMS = [
    ('v_max', float, '직진 최고 속도 [m/s]'),
    ('a_lat', float, '코너 횡가속 한계: 코너 속도 = sqrt(a_lat/곡률)'),
    ('a_dec', float, '코너 앞 감속 [m/s²]'),
    ('a_acc', float, '가속 [m/s²]'),
    ('v_min', float, '최저 속도 [m/s]'),
    ('sharp_turn_v', float, '목표가 60° 넘게 옆일 때 속도'),
    ('lookahead_min', float, 'pure pursuit 최소 전방 거리 [m]'),
    ('lookahead_gain', float, '전방 거리 증가 [s]'),
    ('wheel_limit', float, '|v|+0.1435|w| 상한 [m/s]'),
    ('speed_law', ['curv', 'seg'], '곡률 속도 법칙 (seg: 직진 잡음에 둔감)'),
    ('vertex_turn', ['off', 'pivot', 'arc', 'short'], '90° 코너 처리'),
    ('vertex_chord', float, '코너 검출 현 길이 [m]'),
    ('vertex_min_deg', float, '코너 최소 각도 [deg]'),
    ('vertex_stop_off', float, 'pivot: 꼭짓점 기준 정지 위치 [m] (- = 앞)'),
    ('vertex_w', float, 'pivot: 선회 속도 [rad/s]'),
    ('vertex_radius', float, 'arc: 선회 반지름 [m]'),
    ('vertex_v', float, 'arc: 코너 속도 상한 [m/s]'),
]
PRESETS = {
    '기준 P6_04': [],
    '① pivot (날카로운 코너만)': ['overlay_corner_pivot.yaml'],
    '② 1단계 a_lat 0.10': ['overlay_corner_fast_1_alat010.yaml'],
    '② 2단계 a_lat 0.12 + seg (추천)': ['overlay_corner_fast_2_alat012_seg.yaml'],
}


def baseline_values(extra=()):
    n = MockNode(P6_04_OVERLAYS + list(extra), {'start_hold_s': 0.0})
    return {k: n.params[k].value for k, _, _ in PARAMS}


def runs_available():
    """Runs the simulator is validated on (validate.py; the baseline overlays are P6_04's)."""
    return ['P6_04']


def simulate(run, override, mode, seeds, plant=None, ctx=None):
    """-> list of metric dicts with seed-0 trace."""
    jobs = []
    for sd in range(seeds):
        cfg = {'percep': {'mode': mode, 'noise_cm': 1.0 if mode == 'gt' else (0.5 if sd else 0.0)}}
        if sd:
            r = np.random.default_rng(1000 + sd)
            cfg['plant'] = {'delay': float(r.uniform(0.06, 0.10)), 'gain': float(r.uniform(0.94, 0.97))}
        if plant:
            cfg.setdefault('plant', {}).update(plant)
        jobs.append(('gui', override, cfg, sd, sd == 0))
    return run_jobs(run, jobs, ctx=ctx)


def summary(res):
    fin = [m for m in res if m['status'] == 'finish']
    laps = [m['lap'] for m in fin]
    return dict(n=len(res), finish=len(fin), lap=float(np.mean(laps)) if laps else float('nan'),
                lat_mean=float(np.mean([m['lat_mean'] for m in res])), lat_max=float(np.max([m['lat_max'] for m in res])),
                over2=int(sum(np.sum(np.array(m['sec']) > 2.0) for m in res)), secn=int(sum(len(m['sec']) for m in res)),
                pivots=float(np.mean([sum('turn done' in l for l in m['vertex_log']) for m in res])))


def draw(fig, gt, base, cur, title_cur='현재'):
    fig.clf()
    ax0 = fig.add_subplot(1, 2, 1)
    ax1 = fig.add_subplot(2, 2, 2)
    ax2 = fig.add_subplot(2, 2, 4, sharex=ax1)
    ax0.plot(gt[:, 0], gt[:, 1], '-', color='#999999', lw=4, alpha=0.5, label='정답선')
    T = cur[0]['trace']
    sc = ax0.scatter(T[::3, 1], T[::3, 2], c=T[::3, 6], s=3, cmap='viridis', vmin=0.0, vmax=0.27)
    fig.colorbar(sc, ax=ax0, fraction=0.04, label='명령 속도 [m/s]')
    ax0.set_aspect('equal')
    ax0.set_title(f'{title_cur}: 궤적 (색 = 속도)', fontsize=10)
    ax0.grid(alpha=0.3)
    for res, lab, col in ((base, '기준 P6_04', '#257de0'), (cur, title_cur, '#00b894')):
        if not res:
            continue
        T = res[0]['trace']
        ax1.plot(T[:, 8], T[:, 6], lw=0.9, color=col, label=lab)
        ax2.plot(T[:, 8], T[:, 9] * 100, lw=0.9, color=col, label=lab)
    ax1.set_ylabel('명령 v [m/s]')
    ax1.legend(fontsize=8, loc='lower right')
    ax2.set_ylabel('차축 오차 [cm]')
    ax2.set_xlabel('정답선 위치 s [m]')
    for a in (ax1, ax2):
        a.grid(alpha=0.3)
    fig.tight_layout()


def fonts():
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    have = {f.name for f in font_manager.fontManager.ttflist}
    plt.rcParams['font.family'] = [f for f in ('NanumGothic', 'NanumSquareRound', 'Noto Sans CJK JP', 'DejaVu Sans') if f in have]
    plt.rcParams['axes.unicode_minus'] = False


def smoke(run, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fonts()
    _, gt, _ = load(run)
    base = simulate(run, {}, 'bag', 1)
    cur = simulate(run, {'__overlays__': P6_04_OVERLAYS + ['overlay_corner_fast_2_alat012_seg.yaml']}, 'bag', 1)
    fig = plt.figure(figsize=(13, 6.5))
    draw(fig, gt, base, cur, '② 2단계')
    fig.savefig(out, dpi=70)
    b, c = summary(base), summary(cur)
    print(f"smoke: base lap {b['lap']:.1f} s, stage 2 lap {c['lap']:.1f} s -> {out}")


class App:
    def __init__(self, root, run):
        import tkinter as tk
        from tkinter import ttk
        import matplotlib
        matplotlib.use('TkAgg')
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure
        fonts()
        self.tk, self.root = tk, root
        root.title('코너 속도 튜너 (제어, 시뮬 = P6_04 검증)')
        self.base_vals = baseline_values()
        self.base_res = {}
        left = ttk.Frame(root, padding=8)
        left.pack(side='left', fill='y')
        right = ttk.Frame(root, padding=4)
        right.pack(side='right', fill='both', expand=True)

        row = 0
        ttk.Label(left, text='bag 주행').grid(row=row, column=0, sticky='w')
        self.run = tk.StringVar(value=run)
        ttk.Combobox(left, textvariable=self.run, values=runs_available(), width=14, state='readonly').grid(row=row, column=1, sticky='w')
        row += 1
        ttk.Label(left, text='경로 모드').grid(row=row, column=0, sticky='w')
        self.mode = tk.StringVar(value='bag')
        ttk.Combobox(left, textvariable=self.mode, values=['bag', 'gt'], width=14, state='readonly').grid(row=row, column=1, sticky='w')
        row += 1
        ttk.Label(left, text='시드 수').grid(row=row, column=0, sticky='w')
        self.seeds = tk.IntVar(value=1)
        ttk.Spinbox(left, from_=1, to=10, textvariable=self.seeds, width=6).grid(row=row, column=1, sticky='w')
        row += 1
        ttk.Label(left, text='프리셋').grid(row=row, column=0, sticky='w')
        self.preset = tk.StringVar(value='기준 P6_04')
        cb = ttk.Combobox(left, textvariable=self.preset, values=list(PRESETS), width=30, state='readonly')
        cb.grid(row=row, column=1, sticky='w')
        cb.bind('<<ComboboxSelected>>', lambda e: self.load_preset())
        row += 1
        ttk.Separator(left).grid(row=row, column=0, columnspan=3, sticky='ew', pady=6)
        row += 1
        self.vars = {}
        for key, kind, hlp in PARAMS:
            ttk.Label(left, text=key).grid(row=row, column=0, sticky='w')
            v = tk.StringVar(value=str(self.base_vals[key]))
            if isinstance(kind, list):
                w = ttk.Combobox(left, textvariable=v, values=kind, width=12, state='readonly')
            else:
                w = ttk.Entry(left, textvariable=v, width=14)
            w.grid(row=row, column=1, sticky='w')
            ttk.Label(left, text=hlp, foreground='#666666').grid(row=row, column=2, sticky='w', padx=4)
            self.vars[key] = v
            row += 1
        ttk.Separator(left).grid(row=row, column=0, columnspan=3, sticky='ew', pady=6)
        row += 1
        bf = ttk.Frame(left)
        bf.grid(row=row, column=0, columnspan=3, sticky='w')
        self.btn = ttk.Button(bf, text='시뮬 실행', command=self.start)
        self.btn.pack(side='left')
        ttk.Button(bf, text='overlay yaml 저장', command=self.save).pack(side='left', padx=6)
        ttk.Button(bf, text='기준값으로', command=lambda: (self.preset.set('기준 P6_04'), self.load_preset())).pack(side='left')
        row += 1
        self.status = tk.StringVar(value='프리셋을 고르거나 값을 바꾸고 [시뮬 실행]')
        ttk.Label(left, textvariable=self.status, foreground='#444444', wraplength=520).grid(row=row, column=0, columnspan=3, sticky='w', pady=4)
        row += 1
        self.out = tk.Text(left, width=70, height=9, font=('monospace', 9))
        self.out.grid(row=row, column=0, columnspan=3, sticky='w')

        self.fig = Figure(figsize=(11, 6.5))
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill='both', expand=True)

    def load_preset(self):
        vals = baseline_values(PRESETS[self.preset.get()])
        for k, v in vals.items():
            self.vars[k].set(str(v))

    def override(self):
        ov = {}
        for key, kind, _ in PARAMS:
            s = self.vars[key].get().strip()
            if isinstance(kind, list):
                val = s
            else:
                val = float(s)
            if val != self.base_vals[key]:
                ov[key] = val
        return ov

    def start(self):
        try:
            ov = self.override()
        except ValueError as e:
            self.status.set(f'값 오류: {e}')
            return
        self.btn.state(['disabled'])
        self.status.set(f'시뮬 중... 바꾼 값 {ov or "(없음 = 기준)"}')
        threading.Thread(target=self.work, args=(ov,), daemon=True).start()

    def work(self, ov):
        try:
            run, mode, seeds = self.run.get(), self.mode.get(), int(self.seeds.get())
            key = (run, mode, seeds)
            if key not in self.base_res:
                self.base_res[key] = simulate(run, {}, mode, seeds, ctx='spawn')
            cur = simulate(run, ov, mode, seeds, ctx='spawn')
            self.root.after(0, self.show, run, self.base_res[key], cur, ov)
        except Exception as e:      # shown in the window, the GUI stays usable
            self.root.after(0, self.status.set, f'실패: {e!r}')
            self.root.after(0, self.btn.state, ['!disabled'])

    def show(self, run, base, cur, ov):
        _, gt, _ = load(run)
        draw(self.fig, gt, base, cur)
        self.canvas.draw()
        b, c = summary(base), summary(cur)
        txt = (f"{'':10s}{'완주':>6s}{'랩[s]':>9s}{'오차평균':>9s}{'최대':>7s}{'>2cm구간':>10s}{'pivot':>7s}\n"
               f"{'기준':10s}{b['finish']:>3d}/{b['n']:<2d}{b['lap']:9.1f}{b['lat_mean']:9.2f}{b['lat_max']:7.1f}"
               f"{b['over2']:>6d}/{b['secn']:<3d}{b['pivots']:7.1f}\n"
               f"{'현재':10s}{c['finish']:>3d}/{c['n']:<2d}{c['lap']:9.1f}{c['lat_mean']:9.2f}{c['lat_max']:7.1f}"
               f"{c['over2']:>6d}/{c['secn']:<3d}{c['pivots']:7.1f}\n\n"
               f"랩 차이 {c['lap'] - b['lap']:+.1f} s, 오차 평균 차이 {c['lat_mean'] - b['lat_mean']:+.2f} cm\n"
               f"바꾼 값: {ov}\n(시뮬 결과, 실차 아님)")
        self.out.delete('1.0', 'end')
        self.out.insert('end', txt)
        self.status.set('완료')
        self.btn.state(['!disabled'])

    def save(self):
        from tkinter import filedialog
        try:
            ov = self.override()
        except ValueError as e:
            self.status.set(f'값 오류: {e}')
            return
        if not ov:
            self.status.set('바꾼 값이 없다 (기준과 같음)')
            return
        path = filedialog.asksaveasfilename(defaultextension='.yaml', initialfile='overlay_corner_custom.yaml')
        if not path:
            return
        lines = ['# Corner tuner overlay (experiments/control/corner/gui.py). Put it LAST in extra_params,',
                 '# after the P6_04 set (... overlay_speed_0p26.yaml). Simulator only: not run on the robot.',
                 'follower_node:', '  ros__parameters:']
        for k, v in ov.items():
            lines.append(f'    {k}: {v if not isinstance(v, float) else repr(float(v))}')
        Path(path).write_text('\n'.join(lines) + '\n')
        self.status.set(f'저장: {path}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', default='P6_04')
    ap.add_argument('--smoke', help='no window: run base + stage 2 once and save the figure here')
    a = ap.parse_args()
    if a.smoke:
        smoke(a.run, a.smoke)
        return
    import tkinter as tk
    root = tk.Tk()
    App(root, a.run)
    root.mainloop()


if __name__ == '__main__':
    main()
