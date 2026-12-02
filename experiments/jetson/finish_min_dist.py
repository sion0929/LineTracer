#!/usr/bin/env python3
"""Calculate a finish threshold in follower travel metres."""
import argparse
import math


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('track_m', type=float)
    parser.add_argument('last_crossing_m', type=float)
    parser.add_argument('scale', type=float, help='follower travel / physical metres')
    parser.add_argument('--finish-window-end', type=float,
                        help='last observed finish T in reference travel metres at scale 1 '
                             '(otherwise use 95%% of the track length)')
    args = parser.parse_args()
    if not (math.isfinite(args.track_m) and 0 < args.last_crossing_m < args.track_m
            and math.isfinite(args.scale) and args.scale > 0):
        parser.error('require finite inputs, 0 < last crossing < track length and scale > 0')
    if args.finish_window_end is not None and not 0 < args.finish_window_end <= args.track_m:
        parser.error('finish window end must be in (0, track length]')
    lower = args.last_crossing_m * args.scale
    if args.finish_window_end is None:
        # Official track: the last observed T was at 14.95 m of travel on a 15.70 m centreline.
        finish = 0.95 * args.track_m
        basis = 'conservative estimate, track length x 0.95'
    else:
        finish = args.finish_window_end
        basis = 'observed T window end'
    upper = finish * args.scale
    if not math.isfinite(upper):
        parser.error('scaled finish distance must be finite')
    low, high = max(0.0, lower), min(30.0, upper)  # ROS parameter range
    if not low < high:
        parser.error('no threshold between last crossing and finish within [0, 30] m')
    threshold = round((low + high) / 2, 3)
    if not low < threshold < high:
        parser.error('threshold interval is too narrow to round to 1 mm')
    print(f'finish_min_dist: {threshold:.3f}')
    print(f'Last crossing: {lower:.3f} m, margin {threshold - lower:.3f} m')
    print(f'Finish ({basis}): {upper:.3f} m, margin {upper - threshold:.3f} m')
    print(f'Default 14.0 m margins: crossing {14.0 - lower:+.3f} m, finish {upper - 14.0:+.3f} m')


if __name__ == '__main__':
    main()
