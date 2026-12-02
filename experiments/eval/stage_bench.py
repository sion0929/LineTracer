#!/usr/bin/env python3
"""Replay an Isaac camera MP4 through PerceptionStage and its real LineMap."""
import argparse
import ast
import logging
import math
import os
import re
from collections import defaultdict
from contextlib import ExitStack
from functools import wraps
from pathlib import Path
from time import perf_counter_ns
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

from line_follower import node_core, terrain, vision
from line_follower import perception
from line_follower.perception import stage
from line_follower.perception.log import SLOPE_CODES, load

RULE_PARAMS = Path(__file__).resolve().parents[2] / 'src/line_follower/config/rule.yaml'
# The repository's ROS parameter files use flat keys, scalars and inline lists.
# Preserve hashes inside quoted strings when removing YAML comments.
YAML_TOKEN = re.compile(r"""(?:"(?:[^"\\]|\\.)*"|'(?:[^']|'')*'|[^"'#])+""")


def read_params(path):
    """Read the flat ROS YAML subset used by rule.yaml and the Isaac overlays."""
    scopes = {'/**': {}, 'follower_node': {}}
    scope = None
    in_params = False
    found = False
    for lineno, raw in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
        if not raw.strip() or raw.lstrip().startswith('#'):
            continue
        match = YAML_TOKEN.match(raw)
        if match is None or (raw[match.end():] and raw[match.end()] != '#'):
            raise ValueError(f'{path}:{lineno}: invalid quoting')
        line = match[0].rstrip()
        key, colon, value = line.strip().partition(':')
        indent = len(line) - len(line.lstrip())
        if indent == 0 and colon:
            scope = scopes.get(key)
            in_params = False
        elif scope is None:
            continue
        elif indent == 2 and key == 'ros__parameters' and colon and not value.strip():
            in_params = found = True
        elif indent == 4 and in_params and colon and value.strip():
            value = value.strip()
            if value.lower() in ('true', 'false'):
                parsed = value.lower() == 'true'
            elif value[0] in '[\'"':
                parsed = ast.literal_eval(value)
            elif re.fullmatch(r'[+-]?\d+', value):
                parsed = int(value)
            else:
                try:
                    parsed = float(value)
                except ValueError:
                    if value[0] in '{&*!>|' or value in ('null', '~'):
                        raise ValueError(f'{path}:{lineno}: unsupported YAML value {value!r}')
                    parsed = value
            scope[key] = parsed
        else:
            raise ValueError(f'{path}:{lineno}: expected flat ros__parameters with inline values')
    if not found:
        raise ValueError(f'{path}: no follower_node or /** ros__parameters')
    return scopes['/**'] | scopes['follower_node']


class ReplayNode:
    def __init__(self, overlay):
        self.parameters = {}
        # ROS range descriptors are only needed by actual ROS nodes.
        with (patch.object(node_core, 'ParameterDescriptor', SimpleNamespace),
              patch.object(node_core, 'FloatingPointRange', SimpleNamespace)):
            node_core.declare_follower_parameters(self)
        for path in (RULE_PARAMS, overlay):
            if path is not None:
                for name, value in read_params(path).items():
                    self.declare_parameter(name, value)
        mode = self.get_parameter('perception').value
        if mode != 'rule' or self.get_parameter('far_model').value:
            raise ValueError('stage_bench supports the rule plugin without a learned far model')
        self.perception = perception.make_perception(mode, self)
        self.map = stage.PerceptionStage.make_map(self)
        self.logger = logging.getLogger('stage_bench')
        self.clock = SimpleNamespace(nanoseconds=0)
        self.done = False
        self.pose = None
        self.hist = []
        self.slope_state = 'flat'
        self.rest_pitch = stage.REST_PITCH
        self.rock = self.rock_fast = 0.0
        self.previous_body_pitch = None

    def declare_parameter(self, name, default=None, descriptor=None):
        parameter = SimpleNamespace(value=default)
        self.parameters[name] = parameter
        return parameter

    def has_parameter(self, name):
        return name in self.parameters

    def get_parameter(self, name):
        return self.parameters[name]

    def get_name(self):
        return 'follower_node'

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return self

    def now(self):
        return self.clock

    def pose_at(self, _ts):
        return self.pose

    def body_pitch_at(self, _ts):
        return self.body_pitch

    def pitch_at(self, _ts):
        return self.camera_pitch

    def set_frame(self, data, row, t, dt):
        self.clock.nanoseconds = round(t * 1e9)
        self.pose = tuple(data['pose'][row])
        self.travel = float(data['travel'][row])
        self.camera_pitch = float(data['pitch'][row])
        self.pitch_f = float(data['imu_pitch'][row])
        self.elev = float(data['elev'][row])
        if not math.isfinite(self.pitch_f):
            self.pitch_f = self.camera_pitch - vision.MOUNT_PITCH
        if not math.isfinite(self.camera_pitch):
            self.camera_pitch = (self.pitch_f if math.isfinite(self.pitch_f) else self.rest_pitch) + vision.MOUNT_PITCH
        if not math.isfinite(self.pitch_f):
            self.pitch_f = self.camera_pitch - vision.MOUNT_PITCH
        if not math.isfinite(self.elev):
            self.elev = 0.0
        # Isaac's default camera pitch reflects the raw IMU on flat ground.
        # On ramps it stores the resting camera angle, so use filtered IMU there.
        self.body_pitch = (self.camera_pitch - vision.MOUNT_PITCH
                           if abs(self.pitch_f) <= math.radians(3.0) else self.pitch_f)
        if self.previous_body_pitch is not None:
            rate = abs(self.body_pitch - self.previous_body_pitch) / dt
            self.rock += -math.expm1(-dt / 0.650) * (rate - self.rock)
            self.rock_fast += -math.expm1(-dt / 0.120) * (rate - self.rock_fast)
        self.previous_body_pitch = self.body_pitch


def image_message(frame, stamp_ns):
    sec, nanosec = divmod(stamp_ns, 1_000_000_000)
    height, width = frame.shape[:2]
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
                           encoding='bgr8', height=height, width=width, step=3 * width,
                           data=frame.tobytes())


def nearest_row(times, t):
    right = int(np.searchsorted(times, t))
    if right == len(times) or (right and t - times[right - 1] <= times[right] - t):
        return right - 1
    return right


def shared_axis(log_count, log_edge, log_res, replay_count, replay_edge):
    """Pair logged cell centres with replay cells that cover the same coordinates."""
    centres = log_edge - (np.arange(log_count) + 0.5) * log_res
    replay_indices = np.floor((replay_edge - centres) / vision.RES).astype(int)
    log_indices = np.flatnonzero((0 <= replay_indices) & (replay_indices < replay_count))
    return log_indices, replay_indices[log_indices]


def shared_grid(grid):
    h, w = grid['shape']
    ly, ry = shared_axis(h, grid['x_far_m'], grid['res_m'], vision.BH, vision.X_FAR)
    lx, rx = shared_axis(w, grid['y_half_m'], grid['res_m'], vision.BW, vision.Y_HALF)
    if not len(ly) or not len(lx):
        raise ValueError('the logged and replay BEV grids do not overlap')
    return np.ix_(ly, lx), np.ix_(ry, rx)


def instrument(stack, elapsed, component, obj, name):
    original = getattr(obj, name)

    @wraps(original)
    def timed(*args, **kwargs):
        start = perf_counter_ns()
        try:
            return original(*args, **kwargs)
        finally:
            elapsed[component] += perf_counter_ns() - start

    stack.enter_context(patch.object(obj, name, timed))


TIMINGS = ('decode', 'plugin', 'hill/terrain', 'obstacle', 'map incl. path', 'log',
           'stage other', 'perception+map', 'total')


def run_benchmark(run_dir, overlay, frame_limit):
    meta, data = load(run_dir / 'perception_log')
    if not data:
        raise ValueError('perception_log has no complete chunks')
    times = data['t']
    if not (np.isfinite(times).all() and np.all(np.diff(times) >= 0)):
        raise ValueError('perception_log timestamps must be finite and sorted')
    if not np.isfinite(data['pose']).all() or not np.isfinite(data['travel']).all():
        raise ValueError('perception_log pose and travel must be finite')
    logged_grid, replay_grid = shared_grid(meta['grid'])
    node = ReplayNode(overlay)
    log_path = node.get_parameter('perception_log').value or os.environ.get('LF_PERCEPTION_LOG')
    if log_path:
        target = Path(log_path).resolve()
        if target.is_relative_to(run_dir.resolve()) or (target.is_dir() and any(target.iterdir())):
            raise ValueError('write the replay perception log to a new or empty directory outside the input run')
    pipeline = stage.PerceptionStage(node)
    if log_path and not pipeline.log.ok:
        raise OSError(f'cannot initialize replay perception log in {log_path}')
    elapsed = defaultdict(int)
    samples = []
    ious = []
    flat_count = 0
    log_unused = 0
    gaps = []
    cap = cv2.VideoCapture(str(run_dir / 'camera.mp4'))
    try:
        fps = cap.get(cv2.CAP_PROP_FPS)
        if not cap.isOpened() or not math.isfinite(fps) or fps <= 0:
            raise OSError(f'cannot open {run_dir / "camera.mp4"} with a valid FPS')
        with ExitStack() as stack:
            for component, obj, names in (
                ('plugin', node.perception, ('process',)),
                ('hill/terrain', pipeline.slope, ('update',)),
                ('hill/terrain', pipeline.hill_memory, ('update', 'mask')),
                ('hill/terrain', terrain, ('estimate', 'line_mask_profile')),
                ('hill/terrain', stage, ('_shape_filters', 'middle_band')),
                ('obstacle', stage.obstacle_mod, ('detect',)),
                ('map incl. path', node.map, ('freeze', 'update', 'update_obstacles')),
                ('log', pipeline.log, ('record',)),
            ):
                for name in names:
                    instrument(stack, elapsed, component, obj, name)

            while frame_limit is None or len(samples) < frame_limit:
                start = perf_counter_ns()
                ok, frame = cap.read()
                decode = perf_counter_ns() - start
                if not ok:
                    break
                t = len(samples) / fps
                row = nearest_row(times, t)
                node.set_frame(data, row, t, 1.0 / fps)
                msg = image_message(frame, node.clock.nanoseconds)
                elapsed.clear()
                start = perf_counter_ns()
                processed = pipeline.process(msg)
                stage_ns = perf_counter_ns() - start
                if not processed:
                    raise RuntimeError(f'PerceptionStage skipped video frame {len(samples)}')
                components = [elapsed[k] for k in TIMINGS[1:6]]
                samples.append((decode, *components, stage_ns - sum(components),
                                stage_ns, decode + stage_ns))
                gaps.append(abs(times[row] - t))
                log_unused += not data['used'][row]

                if data['slope'][row] == SLOPE_CODES['flat']:
                    flat_count += 1
                    line = node.last_observation.line[replay_grid] > 0
                    reference = data['line'][row][logged_grid]
                    union = np.count_nonzero(line | reference)
                    if union:
                        ious.append(np.count_nonzero(line & reference) / union)
        if not samples:
            raise ValueError('camera.mp4 contains no decodable frames')
        print(f'{run_dir.name} | {len(samples)} frames @ {fps:g} Hz | OpenCV {cv2.__version__}'
              f' ({cv2.getNumThreads()} threads) | params={overlay or "rule.yaml"}')
        print(f'BEV {vision.BH}x{vision.BW}, x_far={vision.X_FAR:g} m, y_half={vision.Y_HALF:g} m'
              f' | path map={node.get_parameter("map_path_map").value}'
              f' | obstacle={node.get_parameter("obstacle_detect").value} | log={bool(log_path)}')
        print(f'Nearest log gap p95/max: {1000 * np.percentile(gaps, 95):.2f}/{1000 * max(gaps):.2f} ms'
              f' | matched unused rows (counted per frame): {log_unused}')
        print(f'{"ms/frame":<18} {"mean":>8} {"p50":>8} {"p95":>8} {"max":>8}')
        values = np.asarray(samples) / 1e6
        for name, col in zip(TIMINGS, values.T):
            p50, p95 = np.percentile(col, (50, 95))
            print(f'{name:<18} {col.mean():8.3f} {p50:8.3f} {p95:8.3f} {col.max():8.3f}')
        iou = f'{np.mean(ious):.4f}' if ious else 'n/a'
        print(f'Flat BEV line IoU: {iou} ({len(ious)}/{flat_count} flat frames, empty unions excluded)')
        if log_path:
            start = perf_counter_ns()
            pipeline.log.flush()
            if not pipeline.log.ok:
                raise OSError(f'could not write replay perception log in {log_path}')
            print(f'Final log flush (outside frame timings): {(perf_counter_ns() - start) / 1e6:.3f} ms')
    finally:
        cap.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir', type=Path, help='Isaac output containing camera.mp4 and perception_log/')
    parser.add_argument('--params', type=Path, help='ROS parameter YAML overlay applied after rule.yaml')
    parser.add_argument('--frames', type=int, help='limit replay to the first N video frames')
    args = parser.parse_args()
    if args.frames is not None and args.frames < 1:
        parser.error('--frames must be positive')
    try:
        run_benchmark(args.run_dir, args.params, args.frames)
    except (OSError, ValueError, SyntaxError) as error:
        parser.exit(1, f'{parser.prog}: {error}\n')


if __name__ == '__main__':
    main()
