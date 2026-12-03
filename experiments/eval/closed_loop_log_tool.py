#!/usr/bin/env python3
"""Print control ticks near a timestamp in a closed-loop diagnostic run."""

import argparse
import math
from pathlib import Path
import sys

import numpy as np


def control_chunks(run):
    """Read v1 command logs from a build with the diagnostic writer enabled."""
    directory = run / 'control'
    if not directory.is_dir():
        raise FileNotFoundError(directory)
    for path in sorted(directory.glob('chunk_*.npz')):
        try:
            with np.load(path, allow_pickle=False) as chunk:
                if chunk['version'].item() != 1:
                    raise ValueError(f'{path}: unsupported diagnostic log version')
                rows = chunk['rows']
        except FileNotFoundError:
            continue  # A live writer may retire the chunk before it can be opened.
        yield rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='directory passed as LF_CONTROL_LOG')
    parser.add_argument('--at', type=float, required=True, help='time in seconds')
    parser.add_argument('--window', type=float, default=0.5, help='seconds on either side')
    parser.add_argument('--relative', action='store_true',
                        help='measure from the first retained control tick')
    args = parser.parse_args()
    if not (math.isfinite(args.at) and math.isfinite(args.window) and args.window >= 0):
        parser.error('--at must be finite and --window must be finite and non-negative')

    origin = None
    matched = 0
    first = last = None
    try:
        for rows in control_chunks(args.run):
            if origin is None:
                origin = int(rows[0]['t_ns']) if args.relative else 0
            times = (rows['t_ns'] - origin) * 1e-9
            first = times.min() if first is None else min(first, times.min())
            last = times.max() if last is None else max(last, times.max())
            selected = abs(times - args.at) <= args.window + 1e-9
            for t, row in zip(times[selected], rows[selected]):
                if not matched:
                    print('t[s] state end path[n,m] v[m/s] w[rad/s] blind[m] '
                          'pose_odom[x,y,yaw] target_robot[x,y] path_stamp_ns')
                x, y, yaw = row['pose_odom']
                tx, ty = row['target_robot']
                count, length = row['n_points'], row['path_length_m']
                short = ' (short_path)' if 0 <= count < 2 else ''
                print(f"{t:.6f} {row['state']} {row['end_state']} {count},{length:.3f} "
                      f"{row['v']:.4f} {row['w']:.4f} {row['blind_m']:.3f} "
                      f"{x:.3f},{y:.3f},{yaw:.3f} {tx:.3f},{ty:.3f} {row['path_stamp_ns']}{short}")
                matched += 1
    except (OSError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')
    if first is None:
        parser.exit(1, f'No committed control chunks in {args.run}\n')
    if not matched:
        parser.exit(1, f'No ticks in the requested window (retained range {first:.6f}–{last:.6f} s)\n')


if __name__ == '__main__':
    main()
