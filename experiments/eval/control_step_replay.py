#!/usr/bin/env python3
"""Compare baseline and current commands, optionally checking diagnostic logs too."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from types import ModuleType
from unittest.mock import patch

import cv2
import numpy as np


REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'experiments' / 'isaac'))


def baseline_module(revision, name, path):
    source = subprocess.check_output(['git', 'show', f'{revision}:{path}'], cwd=REPO)
    module = ModuleType(name)
    exec(compile(source, f'{revision}:{path}', 'exec'), module.__dict__)
    return module


def frames(log, shape):
    for chunk in sorted(log.glob('chunk_*.npz')):
        with np.load(chunk, allow_pickle=False) as data:
            fields = [data[key] for key in ('t', 'pose', 'travel', 'imu_pitch', 'elev', 'slope', 'used')]
            masks = {
                key: np.unpackbits(data[key], axis=1, count=shape[0] * shape[1])
                .reshape((-1, *shape)) * 255
                for key in ('line', 'valid', 'add_only', 'far') if key in data
            }
        for i, values in enumerate(zip(*fields)):
            yield chunk.name, i, values, {key: arr[i] for key, arr in masks.items()}


def replay(log, shape, params, revision, out):
    from direct_follower_client import HostNode, make_map
    from line_follower import line_map, node_core
    from line_follower.control.rule import RuleController
    from line_follower.perception.log import SLOPE_CODES
    from line_follower.planning import make_planner

    package = 'src/line_follower/line_follower'
    old_core = baseline_module(revision, 'line_follower._baseline_core', f'{package}/node_core.py')
    old_core.Twist = node_core.Twist
    old_rule = baseline_module(revision, 'line_follower.control._baseline_rule',
                               f'{package}/control/rule.py')

    class BaselineHost(old_core.ControlLoop, HostNode):
        pass

    def make_host(host, controller):
        node = host(params)
        node_core.declare_follower_parameters(node)
        node.init_pose_state()
        node.init_control_state()
        node.path, node.path_end, node.t_point = [], 'open', None
        node.last_observation = node.restorer = None
        node.planner = make_planner(node.get_parameter('planner').value, node)
        node.controller = controller(node)
        return node

    ref = make_host(BaselineHost, old_rule.RuleController)
    off = make_host(HostNode, RuleController)
    on = None
    hosts = [ref, off]
    ref.map = make_map(ref, 'follower_node')
    line_map.WIDE_TURNS = bool(ref.get_parameter('trace_wide').value)
    off.control_log = off.planning_log = None
    if out is not None:
        from line_follower import closed_loop_log as diag

        with patch.dict(os.environ, {'LF_CONTROL_LOG': ''}):
            assert diag.open_log(off, 'control') is None and diag.open_log(off, 'planning') is None
        on = make_host(HostNode, RuleController)
        hosts.append(on)
        with patch.dict(os.environ, {'LF_CONTROL_LOG': str(out)}):
            on.control_log = diag.open_log(on, 'control')
            on.planning_log = diag.open_log(on, 'planning')
            assert on.control_log is not None and on.planning_log is not None

    slopes = {code: name for name, code in SLOPE_CODES.items()}
    counts = Counter()
    expected_commands = []
    planned = 0
    for chunk, i, values, masks in frames(log, shape):
        t, pose, travel, pitch, elev, slope, used = values
        if not np.isfinite(pose).all() or not np.isfinite(pitch):
            counts['skipped'] += 1
            continue
        ns = round(t * 1e9)
        state = slopes.get(int(slope), 'flat')
        for node in hosts:
            node.set_stamp(ns)
            node.pose, node.travel = tuple(map(float, pose)), float(travel)
            node.pitch_f, node.slope_state = float(pitch), state
        if used:
            ref.map.update(masks['line'], masks['valid'], ref.pose,
                           masks.get('add_only'), masks.get('far'), state, float(elev))
            ref.planner.replan()
        if on is None:
            ref.planner.prune()
        for node in hosts[1:]:
            node.path = ref.path.copy()
            node.path_end, node.t_point = ref.path_end, ref.t_point
        if used and on is not None:
            on.diagnostic_path_stamp_ns = ns
            # Snapshot the exact shared planner output before any loop prunes it.
            diag.record_plan(ref, on.planning_log, ns)
            planned += 1
        for node in hosts:
            node.control()
        commands = [(node._cmd.v, node._cmd.w) for node in hosts]
        packed = [struct.pack('!dd', *cmd) for cmd in commands]
        if len(set(packed)) != 1:
            raise SystemExit(f'{log}: {chunk} row {i}: command mismatch {commands}')
        if on is not None:
            expected_commands.append(packed[0])
        counts['compared'] += 1
        counts[state] += 1
        if len(ref.path) >= 2 and not ref.done:
            counts['path_tracking'] += 1
    if on is None:
        if not counts['path_tracking']:
            raise SystemExit(f'{log}: no path-tracking frames compared')
        return counts, {}
    diag.flush_logs(on)

    rows = [chunk['rows'] for chunk in diag.load_chunks(out, 'control')]
    counts['saved_control'] = sum(len(chunk) for chunk in rows)
    counts['saved_planning'] = sum(len(chunk['rows']) for chunk in diag.load_chunks(out, 'planning'))
    if counts['saved_control'] != counts['compared'] or counts['saved_planning'] != planned:
        raise SystemExit(f'{out}: replay exceeded retention or lost log rows: {dict(counts)} / {planned} plans')
    saved_commands = [struct.pack('!dd', row['v'], row['w']) for chunk in rows for row in chunk]
    if saved_commands != expected_commands:
        raise SystemExit(f'{out}: logged commands differ from the baseline')
    states = Counter(str(state) for chunk in rows for state in chunk['state'])
    if not (states['tracking'] or states['sharp_turn']):
        raise SystemExit(f'{log}: no path-tracking frames compared')
    return counts, states


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path, help='format 2 perception log directories')
    parser.add_argument('--baseline', default='0c1089f', help='unmodified git revision')
    parser.add_argument('--params', action='append', default=[], type=Path, help='YAML overlay')
    parser.add_argument('--out', type=Path, help='also compare enabled logging and save it here')
    args = parser.parse_args()
    grids = [json.loads((log / 'meta.json').read_text())['grid'] for log in args.logs]
    keys = dict(LF_X_NEAR='x_near_m', LF_X_FAR='x_far_m', LF_Y_HALF='y_half_m')
    grid = grids[0]
    if any(any(other[key] != grid[key] for key in keys.values()) for other in grids):
        parser.error('all input logs must have the same BEV geometry')
    os.environ.update({env: str(grid[key]) for env, key in keys.items()})

    from direct_follower_client import DEFAULT_PARAMS, load_parameter_files
    from line_follower import vision

    if grid['shape'] != [vision.BH, vision.BW] or grid['res_m'] != vision.RES:
        parser.error('input BEV shape or resolution differs from the replay grid')
    cv2.setNumThreads(1)
    params = load_parameter_files([DEFAULT_PARAMS, *args.params])
    if params.get('controller', 'rule') != 'rule':
        parser.error('this replay compares the rule controller')
    if args.out is None:
        params.update(v_deck=0.0, start_hold_s=0.0)
    else:
        from importlib.util import find_spec

        if find_spec('line_follower.closed_loop_log') is None:
            parser.error('--out requires the proposed closed-loop diagnostic writer')
        args.out.mkdir(parents=True)
    total = Counter()
    for idx, (log, metadata) in enumerate(zip(args.logs, grids)):
        out = None if args.out is None else args.out / f'{idx:02d}_{log.parent.name}'
        counts, states = replay(log, metadata['shape'], params, args.baseline, out)
        total.update(counts)
        state_summary = f' states={dict(states)}' if states else ''
        print(f'{log}: {dict(counts)}{state_summary}', flush=True)
    comparison = 'baseline/OFF' if args.out is None else 'baseline/OFF/ON'
    print(f'Bit-identical {comparison} (v, w): {total["compared"]}/{total["compared"]}')


if __name__ == '__main__':
    main()
