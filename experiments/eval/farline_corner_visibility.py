#!/usr/bin/env python3
"""Estimate nominal BEV visibility along recovered paths and during an in-place scan."""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np


def read_json(path):
    return json.loads(path.read_text())


def projection(target, xy, yaw, grid):
    relative = target - xy
    c, s = math.cos(yaw), math.sin(yaw)
    forward = relative @ np.array([c, s])
    lateral = relative @ np.array([-s, c])
    return int(((forward >= grid['x_near_m']) & (forward <= grid['x_far_m'])
                & (abs(lateral) <= grid['y_half_m'])).sum())


def along(points, distances):
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    xy = np.column_stack([np.interp(distances, arc, axis) for axis in points.T])
    direction = np.column_stack([np.interp(distances + .006, arc, axis) -
                                 np.interp(distances - .006, arc, axis) for axis in points.T])
    return xy, np.arctan2(direction[:, 1], direction[:, 0]), arc


def first_view(target, xy, yaw, grid, stations):
    counts = [projection(target, point, theta, grid) for point, theta in zip(xy, yaw)]
    return [next((round(float(s), 4) for s, count in zip(stations, counts) if count >= n), None)
            for n in (1, 13)]


def evaluated_pose(path, time, map_meta, transform_at_start):
    trajectory = np.load(path / 'trajectory.npy')
    transformed = None
    for file in sorted((path / 'perception_log').glob('chunk_*.npz')):
        with np.load(file) as packed:
            clock, poses = packed['t'], packed['pose']
        if transformed is None:
            xy = [np.interp(clock[0], trajectory[:, 0], trajectory[:, dim]) for dim in (1, 2)]
            transformed = transform_at_start(map_meta, poses[0], xy) or False
        i = int(np.argmin(abs(clock - time)))
        if abs(clock[i] - time) > .001:
            continue
        p = poses[i]
        if transformed:
            rotation, origin, yaw = transformed
            p = np.r_[rotation @ p[:2] + origin, p[2] + yaw]
        return p
    raise ValueError(f'{path} has no pose at {time}')


def analysis(run, gate, anchor, variant, transform_at_start):
    result = read_json(run / 'result.json')
    source = Path(result['map'])
    root = run.parents[4]
    if str(source).startswith('/ws/'):
        source = root / source.relative_to('/ws')
    if not source.is_absolute():
        source = root / source
    meta = read_json(source)
    s_gt = np.asarray(meta['arc_m'])
    gt = np.asarray(meta['centerline'])[:, :2]
    target = np.column_stack([np.interp(anchor + .035 + np.arange(17) * .01, s_gt, axis) for axis in gt.T])
    corner = np.array([np.interp(anchor, s_gt, axis) for axis in gt.T])
    # The first P16 samples lie wholly inside the near blind zone at the
    # pivot. Check a farther section of the same straight arm separately.
    preview_stations = anchor + .31 + np.arange(17) * .01
    preview = np.column_stack([np.interp(preview_stations, s_gt, axis) for axis in gt.T])
    tangent = (target[-1] - target[0]) / np.linalg.norm(target[-1] - target[0])
    normal_distance = abs((preview - corner) @ np.array([-tangent[1], tangent[0]]))
    preview = preview[(normal_distance <= .025) & (preview_stations <= s_gt[-1])]
    grid = read_json(run / 'perception_log/meta.json')['grid']
    reference = gate['reference_s']
    rows = gate['variants'][variant]['samples']
    baseline = gate['variants']['off']['samples']
    chosen = next((c for b, c in zip(baseline, rows)
                   if reference - 1.5 <= c['t'] <= reference + .25 and c['recovery']
                   and (len(b['points']) < 2 or (b['error'] is not None and b['error'] >= .15))), None)
    if chosen is None:
        chosen = min(rows, key=lambda row: abs(row['t'] - reference))
    pose = evaluated_pose(run, chosen['t'], meta, transform_at_start)
    initial = projection(target, pose[:2], pose[2], grid)
    pixels = np.asarray(chosen['points'])
    candidate_view = preview_candidate = [None, None]
    distance = None
    if chosen['recovery'] and len(pixels) >= 2:
        # The capture pose may have already passed some prefix points.
        segments = pixels[1:] - pixels[:-1]
        lengths = np.linalg.norm(segments, axis=1)
        ratios = np.clip(((pose[:2] - pixels[:-1]) * segments).sum(axis=1) /
                         np.maximum(lengths ** 2, 1e-12), 0, 1)
        projected = pixels[:-1] + ratios[:, None] * segments
        near = int(np.argmin(np.linalg.norm(projected - pose[:2], axis=1)))
        start = float(lengths[:near].sum() + ratios[near] * lengths[near])
        distance = float(lengths.sum() - start)
        samples = np.r_[np.arange(.005, distance, .005), distance]
        xy, yaw, _ = along(pixels, start + samples)
        views = np.vstack([pose[:2], xy]), np.r_[pose[2], yaw], grid, np.r_[0., samples]
        candidate_view = first_view(target, *views)
        preview_candidate = first_view(preview, *views)

    # Ideal motion along the correct route is a bend-aware reference, not input to planning.
    travel = np.arange(0., .601, .005)
    xy = np.column_stack([np.interp(chosen['s'] + travel, s_gt, axis) for axis in gt.T])
    half = .01
    tangent = np.column_stack([np.interp(chosen['s'] + travel + half, s_gt, axis) -
                               np.interp(chosen['s'] + travel - half, s_gt, axis) for axis in gt.T])
    ideal = first_view(target, xy, np.arctan2(tangent[:, 1], tangent[:, 0]), grid, travel)
    scan_angles = np.radians(np.arange(0, 181))
    def scan_at_pivot(points):
        return [first_view(points, np.repeat(corner[None], len(scan_angles), axis=0),
                           pose[2] + direction * scan_angles, grid, np.degrees(scan_angles))
                for direction in (1, -1)]

    scan = scan_at_pivot(target)
    preview_scan = scan_at_pivot(preview)
    return dict(case=gate['name'], at_s=chosen['t'], recovery=chosen['recovery'],
                initial=initial, remaining_m=distance, predicted_view_m=candidate_view,
                ideal_view_m=ideal, pivot_max_range_m=float(np.linalg.norm(target - corner, axis=1).max()),
                scan_view_deg=scan, preview_count=len(preview),
                preview_initial=projection(preview, pose[:2], pose[2], grid),
                preview_predicted_view_m=preview_candidate, preview_scan_view_deg=preview_scan)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lead', type=Path, required=True)
    parser.add_argument('--gates', type=Path, required=True)
    parser.add_argument('--p16', type=Path, required=True)
    parser.add_argument('--variant', default='seen')
    args = parser.parse_args()
    sys.path.insert(0, str(args.p16 / 'experiments/eval'))
    from uturn_erase import start_transform
    from v10_corner_registration import ANCHORS

    for file in sorted(args.gates.glob('failure__*.json')):
        gate = read_json(file)
        batch, name = gate['name'].split('/')
        anchor = next((s for map_name, s in ANCHORS.items() if name.endswith(map_name)), None)
        if anchor is None:
            continue
        row = analysis(args.lead / batch / name, gate, anchor, args.variant, start_transform)
        print(json.dumps(row))


if __name__ == '__main__':
    main()
