#!/usr/bin/env python3
"""Open-loop RulePlanner candidate gates using P16's recorded BEV replay inputs."""

import argparse
import hashlib
import json
import math
import os
import re
import struct
import sys
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np


VARIANTS = {
    'off': '',
    'geometry': ':farline_geometry',
    'seen': ':farline_seen',
    'seen_guard': ':farline_seen,farline_hill_guard',
    'seen_short': ':farline_seen,farline_hill_guard,farline_short_straight',
    'seen_forward': ':farline_seen,farline_hill_guard,farline_short_straight,farline_forward_guard',
    'seen_near': ':farline_seen,farline_hill_guard,farline_short_straight,farline_forward_near',
    'seen_evidence': (':farline_seen,farline_hill_guard,farline_short_straight,farline_forward_near,'
                      'farline_turn_evidence'),
    'seen_arm': (':farline_seen,farline_hill_guard,farline_short_straight,farline_forward_near,'
                 'farline_turn_evidence,farline_turn_arm'),
    'seen_post1': (':farline_seen,farline_hill_guard,farline_short_straight,farline_forward_near,'
                   'farline_turn_evidence,farline_turn_arm,farline_post_descent=1.0'),
    'seen_post15': (':farline_seen,farline_hill_guard,farline_short_straight,farline_forward_near,'
                    'farline_turn_evidence,farline_turn_arm,farline_post_descent=1.5'),
    'straight': ':crossing_straight',
}


def runs(args, failures):
    for name, path, log, build in failures.inventory(args.lead, args.temporary, args.failure_source):
        yield 'failure', name, path, log, build
    for batch, pattern in (('regress3', '[ST]_*'), ('v10_check', 'V*'), ('v10_video_deck', 'tile_*')):
        for path in sorted((args.lead / batch).glob(pattern)):
            result = path / 'result.json'
            if result.is_file() and json.loads(result.read_text())['complete']:
                log = path / 'lab.log' if batch != 'v10_video_deck' else path.parent / f'{path.name}_client.log'
                yield 'finished', f'{batch}/{path.name}', path, log, (
                    '1c3e3c9' if batch == 'v10_video_deck' else '0c1089f')
    for batch in ('v10_video', 'v10_video_deck'):
        path = args.lead / batch / 'official'
        log = path / 'client.log' if batch == 'v10_video' else path.parent / 'official_client.log'
        match = re.search(r'\bcode=([a-f0-9]+)', log.read_text())
        yield 'official', f'{batch}/official', path, log, match[1] if match else '1c3e3c9'
    for path in sorted((args.temporary / 'v10_isaac_official').glob('V10_*')):
        yield 'official', f'v10_isaac_official/{path.name}', path, None, '5224071'


def angle(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def branch_at(points, station, route, arc):
    xy = np.array([np.interp(station, arc, dim) for dim in route.T])
    if len(points) < 2:
        return None
    distances = np.linalg.norm(points - xy, axis=1)
    i = int(np.argmin(distances))
    if distances[i] > 0.065:
        return None
    for q in points[i + 1:]:
        if np.linalg.norm(q - points[i]) >= 0.09:
            return round(math.degrees(angle(points[i], q)), 2)
    return None


def snapshot(node, target, stations, route, arc):
    points = np.asarray(node.path).reshape(-1, 2)
    error = None
    if len(points) >= 2:
        ds = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        ix = (ds >= 0.08) & (ds <= 0.40)
        if ix.any():
            error = float(np.sqrt(np.sum((points[ix, None] - target[None]) ** 2, axis=2)).min(axis=1).max())
    return dict(points=points.tolist(), error=error,
                branches=[branch_at(points, s, route, arc) for s in stations])


def cache_map_queries(mirror):
    """Share identical read-only queries between variants inside a frame."""
    snap = mirror.snap
    trace = mirror.trace

    @lru_cache(maxsize=512)
    def cached_snap(x, y, radius):
        return snap(x, y, radius)

    def frame_snap(x, y, radius=0.06, layer=None):
        if layer is not None:
            return snap(x, y, radius, layer)
        return cached_snap(x, y, radius)

    @lru_cache(maxsize=128)
    def cached_trace(x, y, heading, length, step):
        points, end = trace(x, y, heading, length, step)
        return tuple(points), end

    def frame_trace(x, y, heading, length=0.8, step=0.02):
        points, end = cached_trace(x, y, heading, length, step)
        return list(points), end

    def clear():
        cached_snap.cache_clear()
        cached_trace.cache_clear()

    mirror.snap = frame_snap
    mirror.trace = frame_trace
    return clear


def replay(args, job, failures, reader):
    group, name, path, log, build = job
    if not (path / 'perception_log/meta.json').exists():
        return dict(group=group, name=name, missing='perception_log')
    from line_follower import line_map, vision
    from line_follower.split import codec

    historical = args.history / build
    host, seed, _, meta, _ = failures.follower(path, log, historical)
    grid = meta['grid']
    vision.X_NEAR, vision.X_FAR, vision.Y_HALF = grid['x_near_m'], grid['x_far_m'], grid['y_half_m']
    vision.BH, vision.BW = grid['shape']
    line_map.PATCH = max(520, 2 * math.ceil(math.hypot(vision.X_FAR, vision.Y_HALF) / line_map.RES) + 20)
    maps = host.build_split_maps(seed)
    raw, refined, mirror = maps['map'], maps['path'], maps['plan']
    clear_queries = cache_map_queries(mirror)
    trace_ends = []
    if args.finish_min_dist is not None:
        trace = mirror.trace

        def observed_trace(*pos, **opts):
            points, end = trace(*pos, **opts)
            trace_ends.append(end)
            return points, end

        mirror.trace = observed_trace
    variants = args.variants.split(',')
    models, digests, counts = {}, {}, {}
    for variant in variants:
        planner = 'judge' if variant == 'judge' else 'rule' + VARIANTS[variant]
        params = {**seed._params, 'planner': planner}
        if args.finish_min_dist is not None:
            params['finish_min_dist'] = args.finish_min_dist
        node = host.HostNode(params)
        node.init_pose_state()
        node.init_control_state()
        node.path, node.path_end, node.t_point = [], 'open', None
        node.last_observation = node.restorer = None
        node.controller = host.make_controller(node.get_parameter('controller').value, node)
        node.planner = host.make_planner(planner, node)
        node.map = mirror
        models[variant] = node
        digests[variant] = hashlib.sha256()
        counts[variant] = dict(valid=0, cap=0, recovery=0, rejected=0, changed=0, scan=0, bridge=0, samples=[])
    result = json.loads((path / 'result.json').read_text())
    traj = np.load(path / 'trajectory.npy')
    if group != 'finished' or args.audit or args.events:
        route, arc, map_meta = failures.gt_track(result, args.lead.resolve().parents[2])
    else:
        route = arc = None
        map_meta = {} if result['map'] == 'official' else failures.gt_track(result, args.lead.resolve().parents[2])[2]
    if group == 'failure':
        onset, end = failures.anchors(traj, result['reason'])
        onset = max(0, min(onset, end - 1.0))
    stations = (10.23, 13.42) if group == 'official' else ()
    audit = None
    audit_rows = []
    slope_counts = {}
    if args.audit or args.events:
        from farline_audit import Audit
        from line_follower.planning import route_policy, rule
        audit = Audit(rule, route_policy, route, arc, record_gaps=args.audit,
                      scan_details=args.scan_diagnostics)
    transform = None
    frames = 0
    for arrays in reader.chunks(path / 'perception_log', grid['shape']):
        for i, (time, pose) in enumerate(zip(arrays['t'], arrays['pose'])):
            if not arrays['used'][i] or not np.isfinite(pose).all() or not np.isfinite(time):
                continue
            if not frames:
                xy = [np.interp(time, traj[:, 0], traj[:, dim]) for dim in (1, 2)]
                transform = reader.start_transform(map_meta, pose, xy)
            if transform is not None:
                rotation, origin, yaw = transform
                pose = np.r_[rotation @ pose[:2] + origin, pose[2] + yaw]
            frames += 1
            pose = tuple(map(float, pose))
            slope = codec.SLOPE_NAMES.get(int(arrays['slope'][i]), 'flat')
            elev = float(arrays['elev'][i])
            add = arrays['add_only'][i] if 'add_only' in arrays else None
            far = arrays['far'][i]
            rect = raw.update(arrays['line'][i] * np.uint8(255), arrays['valid'][i] * np.uint8(255),
                              pose, add_only=add * np.uint8(255) if add is not None and add.any() else None,
                              far_mask=far if far.any() else None, slope=slope, elev=elev)
            patch = codec.make_patch(raw, rect)
            if refined is not None:
                touched = codec.paste_patch(refined, patch)
                patch = codec.make_refined_patch(refined, touched)
            codec.paste_patch(mirror, patch)
            clear_queries()
            sample = group == 'failure' and onset - 2.0 <= time <= end
            if group == 'official':
                progress = float(np.interp(time, traj[:, 0], traj[:, 3]))
                sample = any(-0.42 <= progress - s <= 0.09 for s in stations)
            if sample:
                progress = float(np.interp(time, traj[:, 0], traj[:, 3]))
                target = failures.sample_route(arc, route, np.linspace(progress - 0.04, progress + 0.6, 65))
            reference = None
            if audit:
                progress = float(np.interp(time, traj[:, 0], traj[:, 3]))
                if group != 'finished':
                    target = failures.sample_route(arc, route, np.linspace(progress - 0.04, progress + 0.6, 65))
                audit_frame = dict(frame=frames, t=float(time), s=progress, slope=slope)
                slope_counts[slope] = slope_counts.get(slope, 0) + 1
            for variant, node in models.items():
                node.pose, node.slope_state, node.elev = pose, slope, elev
                node.travel, node.pitch_f = float(arrays['travel'][i]), float(arrays['imu_pitch'][i])
                trace_ends.clear()
                if audit:
                    audit.gaps, audit.redirect, audit.pivot, audit.scan_start = [], None, None, None
                if args.scan_diagnostics:
                    previous_length = sum(math.dist(a, b) for a, b in zip(node.path, node.path[1:]))
                node.planner.replan()
                counts_v = counts[variant]
                if args.finish_min_dist is not None:
                    if 't' in trace_ends:
                        counts_v.setdefault('first_trace_t', (float(time), node.travel))
                    if node.path_end == 't':
                        counts_v.setdefault('first_path_t', (float(time), node.travel))
                    if node.t_point is not None:
                        counts_v.setdefault('first_finish_lock', (float(time), node.travel, node.t_point))
                path_array = np.asarray(node.path, dtype='<f8').reshape(-1, 2)
                fn = node.planner
                local = getattr(fn, 'last_local', None)
                capped = bool(local and local['speed_limit'] < node.get_parameter('v_max').value - 1e-6)
                recovery = bool(getattr(fn, '_recovery_active', False))
                rejected = bool(getattr(fn, '_farline_rejected', False))
                scan = int(local.get('turn_request', 0)) if local else 0
                bridge = getattr(fn, '_corner_bridge', None) is not None
                data = (struct.pack('<I', len(path_array)) + path_array.tobytes() + node.path_end.encode()
                        + np.asarray(node.t_point or (math.nan, math.nan), dtype='<f8').tobytes())
                digest = digests[variant]
                digest.update(data)
                if local:
                    digest.update(np.asarray(local['points'], dtype='<f8').tobytes())
                    digest.update(struct.pack('<Id', local['predicted'], local['speed_limit']))
                    if scan:
                        digest.update(struct.pack('<b', scan))
                if variant == 'off':
                    reference = data
                changed = reference is not None and data != reference
                valid = any(math.dist(a, b) > 1e-6 for a, b in zip(node.path, node.path[1:]))
                counts_v['changed'] += changed
                counts_v['valid'] += valid
                if audit:
                    row = dict(valid=valid, cap=capped, scan=scan, bridge=bridge, changed=changed)
                    if getattr(fn, '_post_descent_active', False):
                        row['post_descent'] = True
                    if audit.scan_start:
                        row['scan_start'] = dict(audit.scan_start, previous_length=previous_length,
                                                 gt=audit.visible_after(audit.scan_start['pivot'], progress, pose,
                                                                        grid, arrays['valid'][i], arrays['line'][i]))
                    if audit.gaps:
                        row['gaps'] = audit.gaps
                    if audit.redirect is not None:
                        row['redirect'] = audit.redirect
                    if scan or capped or not valid or changed or audit.gaps or audit.redirect is not None:
                        sweep = getattr(fn, '_corner_scan', None)
                        pivot = (sweep.pivot if sweep is not None else audit.pivot or
                                 (node.path[-1] if node.path and not valid else pose[:2]))
                        row['terrain'], row['station'] = audit.classify(pivot, progress)
                        row['pivot'] = pivot
                    if group == 'official' or group == 'failure':
                        row['error'] = snapshot(node, target, (), route, arc)['error']
                    if group == 'failure' and len(node.path) == 1:
                        end_point = node.path[0]
                        c, s = math.cos(pose[2]), math.sin(pose[2])
                        row['one'] = dict(ahead=(end_point[0] - pose[0])*c + (end_point[1] - pose[1])*s,
                                          empty=sum(mirror.path_state_at(pose[0] + d*c, pose[1]+d*s) == 1
                                                    for d in (.035, .06, .09, .12, .16)))
                    audit_frame[variant] = row
                counts_v['cap'] += capped
                counts_v['recovery'] += recovery
                counts_v['rejected'] += rejected
                counts_v['scan'] += scan != 0
                counts_v['bridge'] += bridge
                if sample:
                    entry = snapshot(node, target, stations, route, arc)
                    entry.update(t=float(time), s=progress, capped=capped, recovery=recovery,
                                 rejected=rejected, changed=changed, scan=scan, bridge=bridge,
                                 predicted=local['predicted'] if local else 0,
                                 post_descent=bool(getattr(fn, '_post_descent_active', False)))
                    counts_v['samples'].append(entry)
            if audit and (group != 'finished' or any(
                    row.get('terrain') for row in (audit_frame[v] for v in variants))):
                audit_rows.append(audit_frame)
    for variant, digest in digests.items():
        counts[variant]['sha256'] = digest.hexdigest()
    outcome = dict(group=group, name=name, build=build, frames=frames, variants=counts,
                   map_layer=seed.get_parameter('map_planning_layer').value)
    if group == 'failure':
        outcome.update(reference_s=onset, end_s=end)
    if audit:
        outcome.update(audit=audit_rows, slopes=slope_counts)
    return outcome


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lead', type=Path, required=True)
    parser.add_argument('--temporary', type=Path, default=Path('/tmp'))
    parser.add_argument('--p16', type=Path, required=True)
    parser.add_argument('--failure-source', type=Path, required=True)
    parser.add_argument('--history', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--variants', default='off,geometry,seen,straight')
    parser.add_argument('--audit', action='store_true')
    parser.add_argument('--events', action='store_true', help='record activation and terrain without gap tracing')
    parser.add_argument('--scan-diagnostics', action='store_true', help='record scan-onset evidence with --audit')
    parser.add_argument('--manifest', type=Path, help='restrict runs to the listed batch/run IDs')
    parser.add_argument('--select', default='.')
    parser.add_argument('--finish-min-dist', type=float,
                        help='override finish_min_dist and record T-path/locked-finish events')
    parser.add_argument('--shard', type=int, default=0)
    parser.add_argument('--shards', type=int, default=1)
    args = parser.parse_args()
    source = Path(__file__).resolve().parents[2]
    runtime = Path(os.environ.get('FARLINE_RUNTIME_ROOT', source))
    sys.path[:0] = [str(runtime / 'experiments/isaac'), str(runtime / 'src/line_follower'),
                    str(args.p16 / 'experiments/eval')]
    import uturn_erase as reader
    import v10_failure_cases as failures

    cv2.setNumThreads(1)
    jobs = [j for j in runs(args, failures) if re.search(args.select, f'{j[0]}/{j[1]}')]
    if args.manifest:
        manifest = set(args.manifest.read_text().splitlines())
        jobs = [j for j in jobs if j[1] in manifest]
    jobs.sort(key=lambda j: {'failure': 0, 'official': 1, 'finished': 2}[j[0]])
    args.out.mkdir(parents=True, exist_ok=True)
    for job in jobs[args.shard::args.shards]:
        group, name, *_ = job
        output = args.out / f"{group}__{name.replace('/', '__')}.json"
        if output.exists():
            continue
        row = replay(args, job, failures, reader)
        temporary = output.with_suffix('.tmp')
        temporary.write_text(json.dumps(row))
        temporary.replace(output)
        print(group, name, row.get('frames', row.get('missing')), flush=True)


if __name__ == '__main__':
    main()
