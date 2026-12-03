#!/usr/bin/env python3
"""Compare old and new default control on archived poses and paths, offline."""
import argparse
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import types

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'experiments' / 'planning'))
sys.path.insert(0, str(ROOT / 'experiments' / 'isaac'))
from offline_eval import set_grid_env


def load_baseline(module_name, relative_path, ref, **attrs):
    source = subprocess.check_output(['git', 'show', f'{ref}:{relative_path}'], cwd=ROOT)
    module = types.ModuleType(module_name)
    module.__dict__.update(attrs)
    exec(compile(source, f'{ref}:{relative_path}', 'exec'), module.__dict__)
    return module


def compare_tick(hosts, t, pose, path, end, goal, travel, pitch):
    commands = []
    for host in hosts:
        host.set_stamp(round(t * 1e9))
        host.pose, host.path, host.path_end, host.t_point = pose, list(path), end, goal
        host.travel, host.pitch_f = travel, pitch
        host.control()
        commands.append((host._cmd.v, host._cmd.w))
    if struct.pack('dd', *commands[0]) != struct.pack('dd', *commands[1]):
        raise AssertionError(f'At t={t:.6f}, baseline and candidate differ: {commands}')
    return commands[1]


def replay_snapshots(root, make_hosts):
    count, missing = 0, 0
    for file in sorted(root.rglob('snap[0-9]*.npz')):
        parent = file.parent
        inputs = parent / 'shadow.npz'
        telemetry = parent / 'telemetry.csv'
        if not inputs.exists() or not telemetry.exists():
            continue
        with np.load(file) as snap, np.load(inputs) as shadow:
            if not {'path', 'pose', 't'}.issubset(snap.files):
                continue
            t = float(snap['t'])
            i = int(np.searchsorted(shadow['t'], t - 1e-7))
            if i == len(shadow['t']) or abs(shadow['t'][i] - t) > 1e-6:
                continue
            travel, pitch = float(shadow['travel'][i]), float(shadow['pitch'][i])
            end = {1: 't', 2: 'len'}.get(shadow['end'][i], 'open')
            pose, path = tuple(snap['pose']), snap['path'].tolist()
        trace = np.genfromtxt(telemetry, delimiter=',', names=True)
        before = np.nonzero((trace['t'] < t) & np.isfinite(trace['cmd_v']) &
                            np.isfinite(trace['cmd_w']))[0]
        if not len(before):
            continue
        hosts = make_hosts()
        for host in hosts:
            host.v_cmd = float(trace['cmd_v'][before[-1]])
            host.w_cmd = float(trace['cmd_w'][before[-1]])
        compare_tick(hosts, t, pose, path, end, None, travel, pitch)
        count += 1
        missing += len(hosts[1].path) < 2
    print(f'{root.name}: recorded snapshots {count}, <2 points after prune {missing}')
    return count


def replay_perception(run, make_hosts):
    from line_follower import vision
    from line_follower.perception.log import load
    from line_follower.perception.stage import PerceptionStage
    from line_follower.split.codec import SLOPE_NAMES

    meta, data = load(run / 'perception_log')
    grid = meta['grid']
    if (grid['x_near_m'], grid['x_far_m'], grid['y_half_m'], tuple(grid['shape'])) != (
            vision.X_NEAR, vision.X_FAR, vision.Y_HALF, (vision.BH, vision.BW)):
        raise ValueError(f'{run}: use a separate invocation for a different BEV grid')
    planner_node, candidate = hosts = make_hosts()
    planner_node.map = PerceptionStage.make_map(planner_node)
    trajectory = np.load(run / 'trajectory.npy')
    count, no_path, short = 0, 0, 0
    examples = []
    short_since = None
    for i in np.nonzero(data['used'])[0]:
        ts = float(data['t'][i])
        pose = tuple(data['pose'][i])
        travel = float(data['travel'][i])
        pitch = float(data['imu_pitch'][i])
        if not all(map(math.isfinite, (*pose, ts))):
            continue
        pitch = pitch if math.isfinite(pitch) else 0.0
        elev = float(data['elev'][i])
        slope = SLOPE_NAMES.get(int(data['slope'][i]), 'flat')
        planner_node.slope_state = slope
        planner_node.pose, planner_node.travel, planner_node.pitch_f = pose, travel, pitch
        planner_node.map.update(data['line'][i].astype(np.uint8) * 255,
                                data['valid'][i].astype(np.uint8) * 255, pose,
                                add_only=data['add_only'][i] if 'add_only' in data else None,
                                far_mask=data['far'][i],
                                slope=slope, elev=elev if math.isfinite(elev) else 0.0)
        planner_node.planner.replan()
        v, w = compare_tick(hosts, ts, pose, planner_node.path, planner_node.path_end,
                            planner_node.t_point, travel, pitch)
        count += 1
        path = candidate.path
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        no_path += len(path) < 2
        short += len(path) >= 2 and length <= 0.10
        if len(path) >= 2 and length > 0.10:
            short_since = None
        elif short_since is None or (not path and ts - short_since > 0.5):
            short_since = ts
            if ts > 1.0:
                # Trajectory has time and world x/y, but no commanded speed or heading.
                a, b, c = np.searchsorted(trajectory[:, 0], [ts - 0.2, ts, ts + 0.2])
                if 0 <= a < b < c < len(trajectory):
                    xy = trajectory[:, 1:3]
                    distance = np.linalg.norm(np.diff(xy[b:c + 1], axis=0), axis=1).sum()
                    d0, d1 = xy[b] - xy[a], xy[c] - xy[b]
                    turn = math.degrees(math.remainder(
                        math.atan2(d1[1], d1[0]) - math.atan2(d0[1], d0[0]), math.tau))
                    if min(np.linalg.norm(d0), np.linalg.norm(d1)) < 0.002:
                        turn = None
                    examples.append(dict(frame=int(i), t=round(ts, 3), n=len(path),
                                         length=round(length, 3), replay_v=round(v, 3),
                                         replay_w=round(w, 3), distance_200ms=round(distance, 3),
                                         travel_direction_deg=round(turn, 1) if turn is not None else None))
    print(f'{run.name}: reconstructed frames {count}, <2 points {no_path}, 2+ points <=10 cm {short}')
    print(json.dumps(examples))
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', required=True)
    parser.add_argument('--snapshots', nargs='*', default=[], type=Path)
    parser.add_argument('--perception', nargs='*', default=[], type=Path)
    parser.add_argument('--params', nargs='+', type=Path,
                        default=[ROOT / 'src/line_follower/config/rule.yaml'])
    args = parser.parse_args()
    if args.perception:
        set_grid_env(json.loads((args.perception[0] / 'perception_log/meta.json').read_text()))
    cv2.setNumThreads(1)
    from direct_follower_client import HostNode, load_parameter_files
    from line_follower import node_core
    from line_follower.control.rule import RuleController
    from line_follower.planning import make_planner

    source = 'src/line_follower/line_follower/'
    old_core = load_baseline('line_follower._baseline_core', source + 'node_core.py', args.baseline)
    old_core.Twist = node_core.Twist
    old_rule = load_baseline('line_follower.control._baseline_rule',
                             source + 'control/rule.py', args.baseline).RuleController
    params = load_parameter_files(args.params)
    params.update(control_path_source='path', control_use_speed_limit=False, control_path_timeout_s=0.0)

    class BaselineNode(HostNode):
        control = old_core.ControlLoop.control

    def make_hosts():
        hosts = []
        for host_type, controller in [(BaselineNode, old_rule), (HostNode, RuleController)]:
            host = host_type(params, 'planning_node')
            node_core.declare_follower_parameters(host)
            host.init_pose_state()
            host.init_control_state()
            host.path, host.path_end, host.t_point = [], 'open', None
            host.last_observation = host.restorer = None
            host.controller = controller(host)
            host.planner = make_planner('rule', host)
            hosts.append(host)
        return hosts

    count = sum(replay_snapshots(root, make_hosts) for root in args.snapshots)
    count += sum(replay_perception(run, make_hosts) for run in args.perception)
    print(f'{count} control ticks matched bit for bit')
    return 0 if count else 1


if __name__ == '__main__':
    sys.exit(main())
