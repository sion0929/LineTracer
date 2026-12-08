#!/usr/bin/env python3
"""Final paired comparison: every config x the same seeds x both path modes -> JSON + seed-0 traces.

  python3 experiments/control/corner/evaluate.py P6_04 --seeds 10 --out ~/lf_ctrl_corner/results/final

Seed 0 = nominal plant (bag-validated); seeds 1.. vary delay 0.06-0.10 s and wheel gain 0.94-0.97 and add
path noise. "Tracking not worse" is judged per section (14 equal sections of the reference up to the
finish T): the count of sections over 2 cm vs the baseline, Fisher exact p.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from batch import run_jobs  # noqa: E402

PIVOT = {'vertex_turn': 'pivot', 'vertex_w': 1.8, 'a_dec': 0.5}
FINAL = {
    'base (P6_04)': {},
    '1 pivot all corners': dict(PIVOT, vertex_stop_off=-0.05, vertex_chord=0.12, a_lat=0.15),
    '1 pivot sharp only': dict(PIVOT, vertex_stop_off=-0.04, a_lat=0.15),
    '2 a_lat 0.10': {'a_lat': 0.10},
    '2 a_lat 0.12': {'a_lat': 0.12},
    '2 a_lat 0.15': {'a_lat': 0.15},
    '2 a_lat 0.12 + seg': {'a_lat': 0.12, 'speed_law': 'seg'},
    '2 a_lat 0.15 + seg': {'a_lat': 0.15, 'speed_law': 'seg'},
}


def seed_cfg(seed, mode):
    if seed == 0:
        return {'percep': {'mode': mode, 'noise_cm': 1.0 if mode == 'gt' else 0.0}}
    r = np.random.default_rng(1000 + seed)
    return {'plant': {'delay': float(r.uniform(0.06, 0.10)), 'gain': float(r.uniform(0.94, 0.97))},
            'percep': {'mode': mode, 'noise_cm': 1.0 if mode == 'gt' else 0.5}}


def fisher(a_bad, a_n, b_bad, b_n):
    from scipy.stats import fisher_exact
    return float(fisher_exact([[a_bad, a_n - a_bad], [b_bad, b_n - b_bad]])[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--seeds', type=int, default=10)
    ap.add_argument('--modes', nargs='*', default=['bag', 'gt'])
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    jobs = []
    for mode in a.modes:
        for label, ov in FINAL.items():
            for sd in range(a.seeds):
                jobs.append((f'{mode}|{label}', ov, seed_cfg(sd, mode), sd, sd == 0))
    t0 = time.time()
    res = run_jobs(a.run, jobs)
    print(f'{len(res)} runs in {time.time() - t0:.0f} s')
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    traces = {}
    for m in res:
        tr = m.pop('trace', None)
        if tr is not None:
            traces[m['label']] = tr
    np.savez_compressed(out / 'traces_seed0.npz', **{k.replace('|', '__'): v for k, v in traces.items()})
    summary = []
    for mode in a.modes:
        base = [m for m in res if m['label'] == f'{mode}|base (P6_04)']
        b_bad = sum(int(np.sum(np.array(m['sec']) > 2.0)) for m in base)
        b_n = sum(len(m['sec']) for m in base)
        for label in FINAL:
            rs = [m for m in res if m['label'] == f'{mode}|{label}']
            fin = [m for m in rs if m['status'] == 'finish']
            bad = sum(int(np.sum(np.array(m['sec']) > 2.0)) for m in rs)
            n = sum(len(m['sec']) for m in rs)
            secs = np.array([m['sec'] for m in rs])
            laps = np.array([m['lap'] for m in fin])
            summary.append(dict(mode=mode, label=label, override=FINAL[label], runs=len(rs), finish=len(fin),
                                lap_mean=float(laps.mean()) if len(laps) else None,
                                lap_sd=float(laps.std()) if len(laps) else None,
                                lat_mean=float(np.mean([m['lat_mean'] for m in rs])),
                                lat_p95=float(np.mean([m['lat_p95'] for m in rs])),
                                lat_max=float(np.max([m['lat_max'] for m in rs])),
                                body_mean=float(np.mean([m['body_mean'] for m in rs])),
                                sec_mean=np.nanmean(secs, axis=0).tolist(), sec_over2=bad, sec_n=n,
                                sec_over2_p=fisher(bad, n, b_bad, b_n),
                                pivots=float(np.mean([sum('turn done' in l for l in m['vertex_log']) for m in rs]))))
    json.dump(dict(summary=summary, runs=res, seeds=a.seeds), open(out / 'final.json', 'w'), indent=1, default=float)
    for mode in a.modes:
        print(f'--- paths: {mode}')
        print(f"{'config':22s} fin    lap [s]     |lat| mean  p95   max   sec>2cm (p vs base)")
        for s in summary:
            if s['mode'] != mode:
                continue
            lap = f"{s['lap_mean']:6.1f}±{s['lap_sd']:.1f}" if s['lap_mean'] else '   -   '
            print(f"{s['label']:22s} {s['finish']:2d}/{s['runs']:2d} {lap}   {s['lat_mean']:5.2f} {s['lat_p95']:5.2f} {s['lat_max']:5.1f}"
                  f"   {s['sec_over2']:3d}/{s['sec_n']} (p {s['sec_over2_p']:.3f})")


if __name__ == '__main__':
    main()
