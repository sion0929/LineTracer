#!/usr/bin/env python3
"""Paired comparison of two bench profiles from results.csv (control part).

  python3 experiments/control/compare.py out/lpc_jd12 --a judge_py --b judge_cpp

Pairs runs by map number (bench names runs <map#>_<profile#>; a map listed twice gets two
numbers). Prints completions, exact McNemar p on the discordant pairs, two-sided Fisher p on the
2x2 completion table (AGENTS.md 7), exact Wilcoxon signed-rank p on the paired progress
(b - a), mean progress, mean speed (progress / sim time, the same startup in both), lap time over
pairs both completed, and mean lateral error.
"""
import argparse
import csv
from collections import defaultdict
from math import comb
from pathlib import Path


def mcnemar(a_only, b_only):
    m = a_only + b_only
    if m == 0:
        return 1.0
    k = min(a_only, b_only)
    return min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m)


def fisher(a_ok, a_n, b_ok, b_n):
    """Two-sided Fisher exact p for completions a_ok/a_n vs b_ok/b_n."""
    ok, n = a_ok + b_ok, a_n + b_n

    def prob(x):
        return comb(a_n, x) * comb(b_n, ok - x) / comb(n, ok)
    p0 = prob(a_ok)
    lo, hi = max(0, ok - b_n), min(a_n, ok)
    return min(1.0, sum(prob(x) for x in range(lo, hi + 1) if prob(x) <= p0 * (1 + 1e-9)))


def wilcoxon(diffs):
    """Two-sided exact Wilcoxon signed-rank p for paired differences: zeros dropped, ties get
    their mean rank, exact permutation distribution of the (doubled, integer) ranks."""
    d = [x for x in diffs if x != 0]
    n = len(d)
    if n == 0:
        return 1.0
    order = sorted(range(n), key=lambda i: abs(d[i]))
    rank2 = [0] * n                 # doubled ranks: integers even with ties
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(d[order[j + 1]]) == abs(d[order[i]]):
            j += 1
        for k in range(i, j + 1):
            rank2[order[k]] = i + j + 2
        i = j + 1
    w = sum(r for r, x in zip(rank2, d) if x > 0)
    count = [1] + [0] * sum(rank2)  # count[s]: sign patterns whose positive doubled ranks sum to s
    for r in rank2:
        for s in range(len(count) - 1, r - 1, -1):
            count[s] += count[s - r]
    lo, hi = sum(count[:w + 1]) / 2 ** n, sum(count[w:]) / 2 ** n
    return min(1.0, 2 * min(lo, hi))


def load(folders):
    runs = defaultdict(dict)        # (folder, map#) -> profile -> row
    for folder in folders:
        with open(Path(folder) / 'results.csv') as f:
            for row in csv.DictReader(f):
                runs[(folder, row['name'].split('_')[0])][row['profile']] = row
    return runs


def num(row, key):
    try:
        return float(row[key])
    except (KeyError, TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folders', nargs='+')
    ap.add_argument('--a', default='judge_py')
    ap.add_argument('--b', default='judge_cpp')
    args = ap.parse_args()
    pairs = [(v[args.a], v[args.b]) for v in load(args.folders).values() if args.a in v and args.b in v]
    if not pairs:
        raise SystemExit('no pairs found')

    def ok(row):
        return row['complete'] == 'True'
    n = len(pairs)
    a_ok, b_ok = sum(ok(a) for a, _ in pairs), sum(ok(b) for _, b in pairs)
    a_only = sum(ok(a) and not ok(b) for a, b in pairs)
    b_only = sum(ok(b) and not ok(a) for a, b in pairs)
    diffs = [(num(b, 'progress_m') or 0.0) - (num(a, 'progress_m') or 0.0) for a, b in pairs]
    print(f'{n} pairs: {args.a} {a_ok}/{n}, {args.b} {b_ok}/{n}; only {args.a} {a_only}, only {args.b} {b_only}; '
          f'McNemar p = {mcnemar(a_only, b_only):.3f}, Fisher p = {fisher(a_ok, n, b_ok, n):.3f}, '
          f'progress Wilcoxon p = {wilcoxon(diffs):.3f}')
    for name, idx in ((args.a, 0), (args.b, 1)):
        rows = [p[idx] for p in pairs]
        prog = [num(r, 'progress_m') or 0.0 for r in rows]
        speed = [num(r, 'progress_m') / num(r, 'sim_sec') for r in rows if num(r, 'sim_sec')]
        lat = [num(r, 'lat_mean') for r in rows if num(r, 'lat_mean') is not None]
        print(f'{name:12s} progress {sum(prog) / n:6.2f} m  speed {sum(speed) / max(1, len(speed)):.3f} m/s  '
              f'lat_mean {100 * sum(lat) / max(1, len(lat)):.2f} cm')
    both = [(num(a, 'lap_sec'), num(b, 'lap_sec')) for a, b in pairs if ok(a) and ok(b)]
    both = [(x, y) for x, y in both if x and y]
    if both:
        print(f'lap (both completed, {len(both)} pairs): {args.a} {sum(x for x, _ in both) / len(both):.1f} s, '
              f'{args.b} {sum(y for _, y in both) / len(both):.1f} s')


if __name__ == '__main__':
    main()
