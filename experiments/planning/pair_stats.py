#!/usr/bin/env python3
"""Paired completion stats of bench outputs: same map + same repetition, two profiles.

  python3 experiments/planning/pair_stats.py out/plan_g20d out/plan_g20e --a rule --b judge

Pairs a run of profile A with the run of profile B on the same map in the same repetition (bench
numbers runs <map#>_<profile#>; a map listed twice gets two map numbers). Reports completions,
the discordant pairs and the exact two-sided McNemar p (binomial on the discordant pairs).
"""
import argparse
import json
from collections import defaultdict
from math import comb
from pathlib import Path


def mcnemar(a_only, b_only):
    m = a_only + b_only
    if m == 0:
        return 1.0
    k = min(a_only, b_only)
    return min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('batches', nargs='+')
    ap.add_argument('--a', default='rule')
    ap.add_argument('--b', default='judge')
    a = ap.parse_args()
    pairs = defaultdict(dict)
    for batch in a.batches:
        for run in Path(batch).iterdir():
            rf, jf = run / 'result.json', run / 'job.json'
            if not rf.is_file() or not jf.is_file():
                continue
            r, j = json.loads(rf.read_text()), json.loads(jf.read_text())
            key = (batch, run.name.split('_')[0])
            pairs[key][j['profile']] = (bool(r['complete']), Path(j['map']).stem)
    n = ok_a = ok_b = a_only = b_only = 0
    per_map = defaultdict(lambda: [0, 0, 0])
    for v in pairs.values():
        if a.a not in v or a.b not in v:
            continue
        (ca, m), (cb, _) = v[a.a], v[a.b]
        n += 1
        ok_a += ca
        ok_b += cb
        a_only += ca and not cb
        b_only += cb and not ca
        per_map[m][0] += 1
        per_map[m][1] += ca
        per_map[m][2] += cb
    print(f'{n} pairs: {a.a} {ok_a}/{n}, {a.b} {ok_b}/{n}; only {a.a} {a_only}, only {a.b} {b_only}, '
          f'McNemar p = {mcnemar(a_only, b_only):.3f}')
    print(f'{"map":12s} runs {a.a:>6s} {a.b:>6s}')
    for m in sorted(per_map):
        k, x, y = per_map[m]
        print(f'{m:12s} {k:4d} {x:6d} {y:6d}')


if __name__ == '__main__':
    main()
