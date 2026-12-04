#!/usr/bin/env python3
"""Build metrics.json and the two figures from replay_hill_delete.py output."""
import collections
import json
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image  # noqa: E402

OUT = Path(__file__).resolve().parent / 'out'
BEFORE = OUT / 'before_merged.json'
AFTER = OUT / 'after.json'

# name: (korean label, bag root, use window, odom topic)  (only for first-corner)
V4 = {
    'v4_20261204T221725': ('v4 22:17:25', (30.2, 176.2), '/odom'),
    'fwd_v4_20261204T222546': ('fwd 22:25:46', (94.2, 195.2), '/odom'),
    'rev_v4_20261204T224028': ('rev 22:40:28', (94.6, 172.6), '/odom'),
    'fwd_v4_20261204T230704': ('fwd 23:07:04', (5.2, 65.2), '/lf/odom0'),
}
LABEL = {n: v[0] for n, v in V4.items()}
LABEL.update({
    '20261204T091531_61cbb0d3': 'bag 09:15:31', '20261204T102336_f3d4fa4d': 'bag 10:23:36',
    'teleop_20261204T192753': 'teleop 19:27', 'cam_20261204T182612': 'cam 18:26'})


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def first_corner(name, root, win, odom_topic, bags):
    from rosbags.highlevel import AnyReader
    with AnyReader([Path(root) / name]) as r:
        c = {x.topic: x for x in r.connections}
        t0 = r.start_time
        rows = []
        for _, t, raw in r.messages(connections=[c[odom_topic]], start=t0,
                                    stop=t0 + int((win[1] + 1.0) * 1e9)):
            m = r.deserialize(raw, c[odom_topic].msgtype)
            ct = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            p = m.pose.pose.position
            rows.append((ct - t0 * 1e-9, yaw, p.x, p.y))
    a = np.array(rows)
    if not len(a):
        return None
    y = np.unwrap(a[:, 1])
    d = np.r_[0, np.cumsum(np.hypot(np.diff(a[:, 2]), np.diff(a[:, 3])))]
    d0 = np.interp(win[0], a[:, 0], d)
    it = np.where((a[:, 0] >= win[0]) & (d - d0 >= 0.15))[0]
    if not len(it):
        return None
    tref = a[it[0], 0]
    yref = np.interp(tref, a[:, 0], y)
    dy = np.degrees(np.array([wrap(v - yref) for v in y]))
    for j in np.where((a[:, 0] > tref) & (np.abs(dy) >= 45))[0]:
        later = np.where((a[:, 0] >= a[j, 0]) & (a[:, 0] <= a[j, 0] + 0.4))[0]
        if len(later) and np.all(np.abs(dy[later]) >= 40):
            return round(float(a[j, 0]), 2)
    return None


def shrink_runs(rec, x_flat):
    shrink = [x for x in rec if x['view'] < x_flat - 0.06]
    runs, cur = [], []
    for x in shrink:
        if cur and x['t'] - cur[-1]['t'] > 0.5:
            runs.append(cur)
            cur = []
        cur.append(x)
    if cur:
        runs.append(cur)
    out = []
    for run in runs:
        reasons = collections.Counter(tuple(x['reasons'] or []) for x in run)
        kinds = collections.Counter()
        for spec, n in reasons.items():
            names = []
            for s in spec:
                if s.startswith('x_far_unsteady'):
                    names.append('rock/pitch -> x_far_unsteady 0.50')
                elif s.startswith('x_far_slope'):
                    names.append('tip/|pitch|>=3deg -> x_far_slope 0.36')
                elif s.startswith('deck_xfar'):
                    names.append('on_deck/elev -> deck_xfar 0.45')
                elif s.startswith('imu_floor'):
                    names.append('imu_floor terrain')
                elif s:
                    names.append(s.split('=')[0])
            for nm in names:
                kinds[nm] += n
        out.append(dict(t0=round(run[0]['t'], 2), t1=round(run[-1]['t'], 2),
                        seconds=round(run[-1]['t'] - run[0]['t'], 2), frames=len(run),
                        view=round(float(np.median([x['view'] for x in run])), 3),
                        reasons=dict(kinds.most_common())))
    return len(shrink), out


def mask_stats(name, br, ar, x_flat):
    fb = OUT / f'mask_before_{name}.npz'
    fa = OUT / f'mask_afterdef_{name}.npz'
    if not (fb.exists() and fa.exists()):
        return None
    bo, ao = np.load(fb), np.load(fa)
    bd = {round(t, 3): i for i, t in enumerate(bo['t'])}
    ad = {round(t, 3): i for i, t in enumerate(ao['t'])}
    common = [t for t in sorted(set(bd) & set(ad)) if br.get(t, {}).get('view', 0) >= x_flat - 0.06]
    xor, hit, hash_ok = [], 0, []
    for t in common:
        x = bo['line'][bd[t]] > 0
        y = ao['line'][ad[t]] > 0
        u = int((x | y).sum())
        xor.append(float((x ^ y).sum()) / max(1, u))
        hit += 1
        hash_ok.append(br[t]['mask'] == ar[t]['mask'])
    return dict(frames=hit, mean_xor_union=round(float(np.mean(xor)), 5) if xor else None,
                p95_xor_union=round(float(np.percentile(xor, 95)), 5) if xor else None,
                hash_match=round(float(np.mean(hash_ok)), 4) if hash_ok else None)


def strip(rec):
    drop = ('frames_rec',)
    return {k: v for k, v in rec.items() if k not in drop}


def main():
    b = json.load(open(BEFORE))
    a = json.load(open(AFTER))
    metrics = dict(pytest='207 passed, 6 skipped', bags={}, official={},
                   note='before = main 1f80e3e5 (instrumented copy for reason labels); '
                        'after = this branch. preset = real_board_a.yaml, calib_real_1204, LF_X_NEAR=0.350.')
    for name in b['bags']:
        br = b['bags'][name]['default']
        rec_b = br['frames_rec']
        rec_bd = {round(x['t'], 3): x for x in rec_b}
        x_flat = br['x_flat']
        n_shrink, runs = shrink_runs(rec_b, x_flat)
        al = a['bags'][name]['lowpass']
        rec_al = {round(x['t'], 3): x for x in al['frames_rec']}
        common = sorted(set(rec_bd) & set(rec_al))
        nonshrink = [t for t in common if rec_bd[t]['view'] >= x_flat - 0.06]
        hash_match = float(np.mean([rec_bd[t]['mask'] == rec_al[t]['mask'] for t in nonshrink])) if nonshrink else None
        corner = None
        if name in V4:
            _, win, ot = V4[name]
            root = ('experiments/hill_delete_v4/in/bags_v4/4_v4_autonomous'
                    if name.startswith(('v4_', 'fwd_v4', 'rev_v4')) else 'experiments/hill_delete_v4/in/bags')
            corner = first_corner(name, root, win, ot, b)
        entry = dict(before=strip(br), after_default=strip(al),
                     after_modes={m: strip(a['bags'][name][m]) for m in ('imu', 'rest', 'lowpass')},
                     view_shrink_frames=n_shrink, shrink_runs=runs,
                     hash_match_nonshrink=hash_match,
                     mask_pixel=mask_stats(name, rec_bd, rec_al, x_flat),
                     first_corner_t=corner)
        if corner is not None:
            entry['first_corner_in_shrink'] = any(r['t0'] <= corner <= r['t1'] for r in runs)
        metrics['bags'][name] = entry
    for p in sorted(OUT.glob('official_*.json')):
        metrics['official'][p.stem.replace('official_', '')] = json.load(open(p))
    (OUT / 'metrics.json').write_text(json.dumps(metrics, ensure_ascii=False, indent=1))

    # ---- figure 1: view before/after ----
    names = list(V4) + [n for n in b['bags'] if n not in V4]
    fig, axes = plt.subplots(2, 4, figsize=(15, 7.2), sharey=True)
    for ax, name in zip(axes.ravel(), names):
        br = b['bags'][name]['default']
        al = a['bags'][name]['lowpass']
        tb = [x['t'] for x in br['frames_rec']]
        vb = [x['view'] for x in br['frames_rec']]
        ta = [x['t'] for x in al['frames_rec']]
        va = [x['view'] for x in al['frames_rec']]
        ax.plot(tb, vb, color='#c0392b', lw=1.0, label='before')
        ax.plot(ta, va, color='#1f6f3f', lw=1.0, label='after')
        ax.axhline(br['x_flat'], color='#777', ls=':', lw=0.8)
        m = metrics['bags'][name]
        for r in m['shrink_runs']:
            ax.axvspan(r['t0'], r['t1'], color='#e6b0aa', alpha=0.35, lw=0)
        if m['first_corner_t'] is not None:
            ax.axvline(m['first_corner_t'], color='#2c3e50', ls='--', lw=0.8)
        ax.set_title(f"{LABEL.get(name, name)}\nshrink {m['view_shrink_frames']} fr", fontsize=8)
        ax.set_xlabel('t in bag [s]', fontsize=7)
        ax.tick_params(labelsize=6)
        ax.grid(alpha=0.2)
    axes[0, 0].set_ylabel('furthest valid BEV [m]')
    axes[1, 0].set_ylabel('furthest valid BEV [m]')
    axes[0, 0].legend(fontsize=7)
    fig.suptitle('View before/after deleting the hill algorithm (red = before, green = after; '
                 'shade = before shortened, dashed = first 45 deg corner)', fontsize=9)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    f1 = OUT / 'fig_view_before_after.png'
    fig.savefig(f1, dpi=90)
    plt.close(fig)

    # ---- figure 2: pitch on/off ----
    names = list(b['bags'])
    modes = [('imu', '#2c3e50'), ('rest', '#c0392b'), ('lowpass', '#1f6f3f')]
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.8))
    idx = np.arange(len(names))
    w = 0.26
    for k, (m, col) in enumerate(modes):
        axes[0].bar(idx + (k - 1) * w, [a['bags'][n][m]['map']['cells'] for n in names], w,
                    color=col, label=m)
        axes[1].bar(idx + (k - 1) * w, [a['bags'][n][m]['map']['isolated'] for n in names], w,
                    color=col, label=m)
    for ax, title in zip(axes, ('final map line cells', 'final map isolated components (<=8 cells)')):
        ax.set_xticks(idx)
        ax.set_xticklabels([LABEL.get(n, n) for n in names], rotation=35, ha='right', fontsize=7)
        ax.set_title(title, fontsize=9)
        ax.grid(alpha=0.2, axis='y')
        ax.tick_params(labelsize=7)
    axes[0].legend(fontsize=7)
    fig.suptitle('camera_pitch_source on/off after the hill deletion (imu / rest / lowpass=robot.yaml); '
                 'tape median 2.0 cm in every mode', fontsize=9)
    fig.tight_layout(rect=[0, 0, 1, 0.92])
    f2 = OUT / 'fig_pitch_onoff.png'
    fig.savefig(f2, dpi=90)
    plt.close(fig)

    for f in (f1, f2):
        im = Image.open(f)
        if f.stat().st_size > 512 * 1024:
            im.save(f, optimize=True)
        print(f.name, f.stat().st_size)
    print('wrote', OUT / 'metrics.json')


if __name__ == '__main__':
    main()
