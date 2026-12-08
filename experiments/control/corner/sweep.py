#!/usr/bin/env python3
"""Corner-strategy sweep in the bag-validated simulator -> JSON of per-run metrics.

  python3 experiments/control/corner/sweep.py P6_04 --set first --seeds 1 --out ~/lf_ctrl_corner/results/first.json

Seeds > 0 vary the plant (delay 0.06-0.10 s, wheel gain 0.94-0.97) and add 0.5 cm path noise; seed 0 is
the nominal (bag-validated) plant.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from batch import run_jobs  # noqa: E402

BASE = {}
SETS = {
    'wide': {
        'base': {},
        'alat008': {'a_lat': 0.08},
        'alat010': {'a_lat': 0.10},
        'alat012': {'a_lat': 0.12},
        'alat015': {'a_lat': 0.15},
        'alat020': {'a_lat': 0.20},
        'alat030': {'a_lat': 0.30},
        'alat015_dec05': {'a_lat': 0.15, 'a_dec': 0.5},
        'alat015_st10': {'a_lat': 0.15, 'sharp_turn_v': 0.10},
        'pivot_c12_fast': {'vertex_turn': 'pivot', 'vertex_chord': 0.12, 'vertex_w': 1.8, 'a_dec': 0.5},
        'pivot_c08_fast': {'vertex_turn': 'pivot', 'vertex_w': 1.8, 'a_dec': 0.5},
        'pivot_c12_alat015': {'vertex_turn': 'pivot', 'vertex_chord': 0.12, 'vertex_w': 1.8, 'a_dec': 0.5, 'a_lat': 0.15},
        'arc_R10_alat015': {'vertex_turn': 'arc', 'vertex_chord': 0.12, 'vertex_radius': 0.10, 'vertex_v': 0.3, 'a_lat': 0.15},
        'arc_R15_alat015': {'vertex_turn': 'arc', 'vertex_chord': 0.12, 'vertex_radius': 0.15, 'vertex_v': 0.3, 'a_lat': 0.15},
    },
    'first': {
        'base': {},
        'pivot': {'vertex_turn': 'pivot'},
        'pivot_c12': {'vertex_turn': 'pivot', 'vertex_chord': 0.12},
        'pivot_c12_w18': {'vertex_turn': 'pivot', 'vertex_chord': 0.12, 'vertex_w': 1.8},
        'pivot_c12_m50': {'vertex_turn': 'pivot', 'vertex_chord': 0.12, 'vertex_min_deg': 50.0},
        'arc_R05': {'vertex_turn': 'arc', 'vertex_chord': 0.12, 'vertex_radius': 0.05, 'vertex_v': 0.3},
        'arc_R08': {'vertex_turn': 'arc', 'vertex_chord': 0.12, 'vertex_radius': 0.08, 'vertex_v': 0.3},
        'arc_R10': {'vertex_turn': 'arc', 'vertex_chord': 0.12, 'vertex_radius': 0.10, 'vertex_v': 0.3},
        'arc_R15': {'vertex_turn': 'arc', 'vertex_chord': 0.12, 'vertex_radius': 0.15, 'vertex_v': 0.3},
        'alat010': {'a_lat': 0.10},
        'alat015': {'a_lat': 0.15},
    },
}


MODE = 'bag'


def seed_cfg(seed):
    if seed == 0:
        return {'percep': {'mode': MODE, 'noise_cm': 1.0 if MODE == 'gt' else 0.0}}
    r = np.random.default_rng(1000 + seed)
    return {'plant': {'delay': float(r.uniform(0.06, 0.10)), 'gain': float(r.uniform(0.94, 0.97))},
            'percep': {'noise_cm': 1.0 if MODE == 'gt' else 0.5, 'mode': MODE}}


def jobs_for(configs, seeds):
    jobs = []
    for label, ov in configs.items():
        o = dict(BASE)
        o.update(ov)
        for sd in range(seeds):
            jobs.append((label, o, seed_cfg(sd), sd, False))
    return jobs


def summarize(res):
    rows = {}
    for m in res:
        rows.setdefault(m['label'], []).append(m)
    out = []
    for label, rs in rows.items():
        fin = [m for m in rs if m['status'] == 'finish']
        laps = [m['lap'] for m in fin]
        out.append(dict(label=label, n=len(rs), finish=len(fin), lap=float(np.mean(laps)) if laps else None,
                        lap_sd=float(np.std(laps)) if laps else None,
                        lat_mean=float(np.mean([m['lat_mean'] for m in rs])),
                        lat_max=float(np.max([m['lat_max'] for m in rs])),
                        body_mean=float(np.mean([m['body_mean'] for m in rs])),
                        sec_worst=float(np.mean([m['sec_worst'] for m in rs])),
                        sec_over2=float(np.mean([m['sec_over2'] for m in rs])),
                        vertex_turns=float(np.mean([sum('turn done' in l for l in m['vertex_log']) for m in rs])),
                        vertex_drops=float(np.mean([sum('dropped' in l for l in m['vertex_log']) for m in rs]))))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--set', default='first')
    ap.add_argument('--seeds', type=int, default=1)
    ap.add_argument('--out')
    ap.add_argument('--mode', default='bag', choices=['bag', 'gt'])
    a = ap.parse_args()
    global MODE
    MODE = a.mode
    t0 = time.time()
    res = run_jobs(a.run, jobs_for(SETS[a.set], a.seeds))
    summ = summarize(res)
    print(f'{len(res)} runs in {time.time() - t0:.0f} s')
    print(f"{'config':16s} fin  lap[s]  |lat|mean  max   body  sec_worst >2cm  turns drops")
    for r in summ:
        lap = f"{r['lap']:6.1f}" if r['lap'] else '   -  '
        print(f"{r['label']:16s} {r['finish']}/{r['n']} {lap}  {r['lat_mean']:5.2f}  {r['lat_max']:5.1f}  {r['body_mean']:5.2f}"
              f"  {r['sec_worst']:5.2f}  {r['sec_over2']:4.1f}  {r['vertex_turns']:5.1f} {r['vertex_drops']:5.1f}")
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        for m in res:
            m.pop('trace', None)
        json.dump(dict(summary=summ, runs=res), open(a.out, 'w'), indent=1, default=float)


if __name__ == '__main__':
    main()
