#!/usr/bin/env python3
"""Compare matched Gazebo hill runs by suite and across suites."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest, fisher_exact

PROFILES = ('v9_raw', 'crest_up062', 'crest_deck_descent')


def report(matches):
    print(f'{len(matches)} maps per arm')
    for name in PROFILES:
        runs = [arms[name] for arms in matches.values()]
        completed = sum(r['complete'] for r in runs)
        progress = np.array([r['max_progress_m'] for r in runs])
        print(f'{name:20s} {completed}/{len(runs)} complete; '
              f'max progress mean/median {progress.mean():.3f}/{np.median(progress):.3f} m')
    for base, candidate in ((PROFILES[0], PROFILES[1]), (PROFILES[0], PROFILES[2]), (PROFILES[1], PROFILES[2])):
        pairs = [(arms[base], arms[candidate]) for arms in matches.values()]
        wins = sum(not a['complete'] and b['complete'] for a, b in pairs)
        losses = sum(a['complete'] and not b['complete'] for a, b in pairs)
        p = binomtest(wins, wins + losses).pvalue if wins + losses else 1.
        totals = [sum(r['complete'] for r in arm) for arm in zip(*pairs)]
        fisher = fisher_exact([(n, len(pairs) - n) for n in totals]).pvalue
        delta = [b['max_progress_m'] - a['max_progress_m'] for a, b in pairs]
        print(f'{base} -> {candidate}: +{wins}/-{losses} complete; '
              f'exact McNemar p={p:.4f}, Fisher p={fisher:.4f}; '
              f'paired progress mean/median {np.mean(delta):+.3f}/{np.median(delta):+.3f} m')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('batch', type=Path)
    args = p.parse_args()
    matches = {}
    for manifest in sorted(args.batch.glob('*/job.json')):
        result = manifest.with_name('result.json')
        r = json.loads(result.read_text())
        if r['reason'].startswith('error:'):
            raise ValueError(f'{result}: {r["reason"]}')
        arms = matches.setdefault(Path(r['map']).stem, {})
        if r['profile'] in arms:
            raise ValueError(f'{result}: duplicate map and profile')
        arms[r['profile']] = r
    if not matches or any(set(arms) != set(PROFILES) for arms in matches.values()):
        raise ValueError('expected one run of each profile for every map')
    for prefix in ('tile_', 'hillv_', ''):
        group = {m: arms for m, arms in matches.items() if m.startswith(prefix)}
        if group:
            print(f'\n{prefix or "all"}')
            report(group)
    print('\nmap            ' + '  '.join(f'{name:>18s}' for name in PROFILES))
    for m, arms in matches.items():
        cells = [f'{arms[name]["max_progress_m"]:6.3f} {"done" if arms[name]["complete"] else "stop"}'
                 for name in PROFILES]
        print(f'{m:15s}' + '  '.join(f'{cell:>18s}' for cell in cells))


if __name__ == '__main__':
    main()
