#!/usr/bin/env python3
"""Simulator gate: the baseline settings in the simulator vs the real lap in the bag, by track position.

  python3 experiments/control/corner/validate.py P6_04 [--out val.png] [--plant key=value ...]
Prints lap times, the time per 1 m of reference line and the mean |lateral| (axle) of both.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim import Reference, Sim, SimCfg, bag_path_library, metrics  # noqa: E402
from track import load  # noqa: E402


def bag_trace(run, gt, fs):
    """Real lap on the reference: (t since move, s, lateral, cmd v) at /cmd_vel times."""
    o, c = run['odom'], run['cmd']
    ref = Reference(gt, fs)
    sb, lb = [], []
    for x, y in o[:, 2:4]:
        _, lat, s = ref.foot(x, y)
        sb.append(s)
        lb.append(lat)
    sb, lb = np.array(sb), np.array(lb)
    t_move = c[np.argmax(np.abs(c[:, 1]) > 1e-4), 0]
    moving = np.nonzero(np.abs(c[:, 1]) > 1e-4)[0]
    t_stop = c[moving[-1], 0]
    m = (c[:, 0] >= t_move) & (c[:, 0] <= t_stop)
    s_c = np.interp(c[m, 0], o[:, 0], sb)
    l_c = np.interp(c[m, 0], o[:, 0], lb)
    return dict(t=c[m, 0] - t_move, s=s_c, lat=l_c, v=c[m, 1], w=c[m, 2], lap=t_stop - t_move)


def per_bin(t, s, edges):
    sm = np.maximum.accumulate(s)
    tt = np.interp(edges, sm, t)
    return np.diff(tt)


def main():
    from replay import parse_set
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--out')
    ap.add_argument('--plant', nargs='*')
    ap.add_argument('--mode', default='bag', choices=['bag', 'gt'])
    a = ap.parse_args()
    run, gt, fs = load(a.run)
    bag = bag_trace(run, gt, fs)
    cfg = SimCfg()
    for k, v in parse_set(a.plant).items():
        setattr(cfg.plant, k, v)
    cfg.percep.mode = a.mode
    sim = Sim(gt, fs, cfg=cfg, bag_lib=bag_path_library(run, gt, fs))
    out = sim.run()
    mm = metrics(out, sim.ref.L, s_end=fs)
    tr = out['trace']
    tr = tr[tr[:, 0] >= out['t_move']]
    t_s = tr[:, 0] - out['t_move']
    edges = np.arange(0.0, fs, 1.0)
    db, ds = per_bin(bag['t'], bag['s'], edges), per_bin(t_s, tr[:, 8], edges)
    print(f"lap  bag {bag['lap']:.1f} s   sim {mm['lap']:.1f} s   ({(mm['lap'] / bag['lap'] - 1) * 100:+.1f} %)")
    print(f"|lat| mean  bag {np.abs(bag['lat']).mean() * 100:.2f} cm   sim {mm['lat_mean']:.2f} cm")
    print('1 m bins dt  bag / sim: ' + ' '.join(f'{x:.1f}/{y:.1f}' for x, y in zip(db, ds)))
    print(f'per-bin |dt| mean {np.mean(np.abs(db - ds)):.2f} s, corr {np.corrcoef(db, ds)[0, 1]:.3f}')
    if a.out:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(15, 10), sharex=True)
        ax[0].plot(bag['s'], bag['v'], lw=0.8, label='bag cmd v')
        ax[0].plot(tr[:, 8], tr[:, 6], lw=0.8, label='sim cmd v')
        ax[0].set_ylabel('v [m/s]')
        ax[1].plot(bag['s'], bag['t'], label='bag')
        ax[1].plot(tr[:, 8], t_s, label='sim')
        ax[1].set_ylabel('time [s]')
        ax[2].plot(bag['s'], bag['lat'] * 100, lw=0.8, label='bag lateral')
        ax[2].plot(tr[:, 8], tr[:, 9] * 100, lw=0.8, label='sim lateral')
        ax[2].set_ylabel('axle lateral [cm]')
        ax[2].set_xlabel('s on reference [m]')
        for x in ax:
            x.grid(alpha=0.3)
            x.legend()
        plt.tight_layout()
        plt.savefig(a.out, dpi=70)


if __name__ == '__main__':
    main()
