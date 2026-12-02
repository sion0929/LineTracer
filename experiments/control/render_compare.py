#!/usr/bin/env python3
"""Side-by-side top-down replay of two bench runs (left vs right), for comparing controllers.

  python3 experiments/control/render_compare.py LEFT_RUN RIGHT_RUN \
      --left-label "기존: main rule 제어" --right-label "현재: sion it25 제어" --out cmp.mp4

A run folder is one bench run (<output>/<NN_MM>/ with telemetry.npz and result.json; results.csv
one level up gives the end reason). Both runs are synced at the moment each robot starts moving
(progress > 2 cm), and played in sim time (--speed 1 = real time). Drawn from the ground truth the
bench recorded: a development / report tool only (rule R1), never part of the robot runtime.
"""
import argparse
import csv
import json
import re
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONTS = ['/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
         '/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',
         '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc']
W, TITLE, PANEL, HUD, CHART = 1280, 56, 640, 112, 150
H = TITLE + PANEL + HUD + CHART
COLORS = [(245, 135, 66), (66, 135, 245)]          # BGR: left blue, right orange
BG, MAT, TRACK = (32, 32, 32), (58, 58, 58), (205, 205, 205)
V_TOP = 0.7                                         # speed colour scale top [m/s]


def font(size):
    for path in FONTS:
        if Path(path).is_file():
            return ImageFont.truetype(path, size, index=1)     # face 1 = Noto Sans CJK KR
    return ImageFont.load_default()


def load(run):
    run = Path(run)
    z = np.load(run / 'telemetry.npz', allow_pickle=False)
    cols = [c.decode() if isinstance(c, bytes) else str(c) for c in z['columns']]
    d = {c: z['data'][:, i].astype(float) for i, c in enumerate(cols)}
    res = json.loads((run / 'result.json').read_text())
    reason = ''
    table = run.parent / 'results.csv'
    if table.is_file():
        with table.open() as f:
            for row in csv.DictReader(f):
                if row['name'] == run.name:
                    reason = row.get('reason', '')
    moving = np.nonzero(d['progress'] > 0.02)[0]
    i0 = int(max(0, moving[0] - 1)) if len(moving) else 0
    t = d['t'] - d['t'][i0]
    track_len = float(z['centerline'][-1, 2]) if z['centerline'].shape[1] > 2 else None
    return dict(t=t, d=d, i0=i0, line=z['centerline'][:, :2].astype(float), res=res, reason=reason,
                track_len=track_len, name=f"{run.parent.name}/{run.name}")


def reason_ko(reason):
    m = re.match(r'off line >([\d.]+)m at ([\d.]+)m', reason or '')
    if m:
        return f'선 이탈 ({float(m[1]) * 100:.0f} cm 초과), {m[2]} m 지점'
    m = re.match(r'stalled at ([\d.]+)m', reason or '')
    if m:
        return f'멈춤 (20 s 진행 없음), {m[1]} m 지점'
    return reason or '중단'


def speed_color(v):
    u = float(np.clip(v / V_TOP, 0.0, 1.0))
    bgr = cv2.applyColorMap(np.uint8([[int(255 * u)]]), cv2.COLORMAP_TURBO)[0, 0]
    return tuple(int(c) for c in bgr)


class Panel:
    def __init__(self, run, x0, lo, scale, color, label):
        self.r, self.x0, self.lo, self.scale, self.color, self.label = run, x0, lo, scale, color, label
        self.trail = np.zeros((PANEL, PANEL, 3), np.uint8)
        self.trail_mask = np.zeros((PANEL, PANEL), np.uint8)
        self.drawn = run['i0']
        self.base = np.full((PANEL, PANEL, 3), BG, np.uint8)
        cv2.rectangle(self.base, self.px(lo + 0.05), self.px(lo + self.span - 0.05), MAT, -1)
        pts = np.array([self.px(p) for p in run['line']], np.int32)
        cv2.polylines(self.base, [pts], False, TRACK, max(2, int(round(0.019 * scale))), cv2.LINE_AA)
        cv2.circle(self.base, tuple(pts[0]), 7, (90, 200, 90), 2, cv2.LINE_AA)       # start
        cv2.circle(self.base, tuple(pts[-1]), 7, (90, 90, 230), 2, cv2.LINE_AA)      # finish

    @property
    def span(self):
        return PANEL / self.scale

    def px(self, p):
        return (int(round((p[0] - self.lo[0]) * self.scale)),
                int(round(PANEL - (p[1] - self.lo[1]) * self.scale)))

    def index(self, T):
        t = self.r['t']
        k = int(np.searchsorted(t, T, side='right')) - 1
        return int(np.clip(k, self.r['i0'], len(t) - 1))

    def draw(self, T):
        d, k = self.r['d'], self.index(T)
        for i in range(self.drawn + 1, k + 1):          # trail: only the new segments
            a, b = self.px((d['x'][i - 1], d['y'][i - 1])), self.px((d['x'][i], d['y'][i]))
            cv2.line(self.trail, a, b, speed_color(d['v'][i]), 3, cv2.LINE_AA)
            cv2.line(self.trail_mask, a, b, 255, 3, cv2.LINE_AA)
        self.drawn = max(self.drawn, k)
        img = self.base.copy()
        m = self.trail_mask > 0
        img[m] = self.trail[m]
        x, y, yaw = d['x'][k], d['y'][k], d['yaw'][k]
        c, s = np.cos(yaw), np.sin(yaw)
        body = [(-0.10, -0.153), (0.18, -0.153), (0.18, 0.153), (-0.10, 0.153)]   # Waffle Pi footprint
        poly = np.array([self.px((x + c * bx - s * by, y + s * bx + c * by)) for bx, by in body], np.int32)
        cv2.fillPoly(img, [poly], (20, 20, 20))
        cv2.polylines(img, [poly], True, self.color, 2, cv2.LINE_AA)
        cv2.arrowedLine(img, self.px((x, y)), self.px((x + 0.25 * c, y + 0.25 * s)), self.color, 2,
                        cv2.LINE_AA, tipLength=0.3)
        return img, k

    def hud(self, draw, k, T, f_big, f_small):
        d, res = self.r['d'], self.r['res']
        ended = T > self.r['t'][-1]
        y0 = TITLE + PANEL + 8
        lat = abs(d['lat'][k]) * 100
        draw.text((self.x0 + 16, y0), f"t {max(0.0, min(T, self.r['t'][-1])):5.1f} s   "
                  f"v {d['v'][k]:.2f} m/s   ω {d['w'][k]:+.2f} rad/s   옆 오차 {lat:4.1f} cm",
                  font=f_small, fill=(230, 230, 230))
        pct = 100.0 * d['progress'][k] / self.r['track_len'] if self.r['track_len'] else 0.0
        draw.text((self.x0 + 16, y0 + 30), f"진행 {d['progress'][k]:5.2f} m ({pct:4.1f} %)",
                  font=f_small, fill=(230, 230, 230))
        bx, by = self.x0 + 390, y0 + 40                 # trail colour = speed
        for i in range(150):
            b, g, r = speed_color(V_TOP * i / 149)
            draw.line([(bx + i, by), (bx + i, by + 10)], fill=(r, g, b))
        draw.text((bx - 70, by - 6), '궤적 속도', font=f_small, fill=(170, 170, 170))
        draw.text((bx + 156, by - 6), f'{V_TOP:g} m/s', font=f_small, fill=(170, 170, 170))
        if ended:
            if res.get('complete'):
                msg, col = f"완주  랩 {self.r['t'][-1]:.1f} s (시뮬레이션 시간)", (120, 230, 120)
            else:
                msg, col = f"실패: {reason_ko(self.r['reason'])}", (110, 110, 255)
            draw.text((self.x0 + 16, y0 + 62), msg, font=f_big, fill=col[::-1])


def chart(img, panels, T, T_end, f_small):
    top = TITLE + PANEL + HUD
    cv2.rectangle(img, (0, top), (W, H), (24, 24, 24), -1)
    x0, x1, y0, y1 = 70, W - 30, top + 18, H - 28
    length = max((p.r['track_len'] or float(np.max(p.r['d']['progress']))) for p in panels)
    cv2.rectangle(img, (x0, y0), (x1, y1), (70, 70, 70), 1)

    def to_px(t, s):
        return (int(x0 + (x1 - x0) * t / T_end), int(y1 - (y1 - y0) * s / length))
    for p in panels:
        t, s = p.r['t'], p.r['d']['progress']
        sel = (t >= 0) & (t <= T)
        if sel.sum() >= 2:
            cv2.polylines(img, [np.array([to_px(a, b) for a, b in zip(t[sel], s[sel])], np.int32)],
                          False, p.color, 2, cv2.LINE_AA)
    cx = to_px(min(T, T_end), 0)[0]
    cv2.line(img, (cx, y0), (cx, y1), (150, 150, 150), 1)
    return (x0, y0, x1, y1, length)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('left')
    ap.add_argument('right')
    ap.add_argument('--left-label', default='left')
    ap.add_argument('--right-label', default='right')
    ap.add_argument('--out', required=True)
    ap.add_argument('--fps', type=float, default=20.0)
    ap.add_argument('--speed', type=float, default=1.0, help='sim seconds per video second')
    ap.add_argument('--hold', type=float, default=3.0, help='seconds to keep the last frame')
    a = ap.parse_args()

    runs = [load(a.left), load(a.right)]
    allp = np.vstack([r['line'] for r in runs] + [np.column_stack((r['d']['x'], r['d']['y'])) for r in runs])
    lo, hi = allp.min(0) - 0.25, allp.max(0) + 0.25
    scale = PANEL / float(max(hi - lo))
    lo = (lo + hi) / 2 - (PANEL / scale) / 2
    panels = [Panel(runs[0], 0, lo, scale, COLORS[0], a.left_label),
              Panel(runs[1], W // 2, lo, scale, COLORS[1], a.right_label)]
    T_end = max(r['t'][-1] for r in runs)
    f_title, f_big, f_small = font(26), font(24), font(19)

    out = Path(a.out)
    writer = None
    for code in ('avc1', 'mp4v'):
        writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*code), a.fps, (W, H))
        if writer.isOpened():
            break
    assert writer is not None and writer.isOpened(), f'cannot open a video writer for {out}'
    n = int((T_end / a.speed + a.hold) * a.fps) + 1
    last = None
    for f in range(n):
        T = min(f * a.speed / a.fps, T_end + 1e-6) if f * a.speed / a.fps <= T_end else T_end + 1.0
        img = np.full((H, W, 3), BG, np.uint8)
        ks = []
        for p in panels:
            view, k = p.draw(T)
            img[TITLE:TITLE + PANEL, p.x0:p.x0 + PANEL] = view
            ks.append(k)
        cv2.line(img, (W // 2, 0), (W // 2, TITLE + PANEL + HUD), (90, 90, 90), 2)
        x0, y0, x1, y1, length = chart(img, panels, T, T_end, f_small)
        pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil)
        for p, k in zip(panels, ks):
            draw.text((p.x0 + 16, 12), p.label, font=f_title, fill=p.color[::-1])
            p.hud(draw, k, T, f_big, f_small)
        draw.text((8, y0 - 4), f'{length:.0f} m', font=f_small, fill=(170, 170, 170))
        draw.text((8, y1 - 18), '0', font=f_small, fill=(170, 170, 170))
        draw.text((x1 - 120, y1 + 4), f'시간 {T_end:.0f} s', font=f_small, fill=(170, 170, 170))
        draw.text((x0 + 8, y0 + 2), '진행 거리 (같은 출발 시각 기준)', font=f_small, fill=(170, 170, 170))
        draw.text((x0, y1 + 4), f'{a.speed:g}배속 재생 (시뮬레이션 시간 기준)', font=f_small, fill=(170, 170, 170))
        frame = cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)
        writer.write(frame)
        last = frame
    writer.release()
    cv2.imwrite(str(out.with_suffix('.png')), last)
    cap = cv2.VideoCapture(str(out))
    frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    print(f'{out}: {frames} frames, {frames / a.fps:.1f} s at {a.fps:g} fps; last frame {out.with_suffix(".png")}')
    for r in runs:
        print(f"  {r['name']}: complete={r['res'].get('complete')} lap={r['res'].get('lap_sec')} "
              f"progress={r['res'].get('progress_m')} m reason={r['reason']!r}")


if __name__ == '__main__':
    main()
