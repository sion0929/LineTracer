#!/usr/bin/env python3
"""Run line_follower perception / planning / control directly against Isaac Drive.

Host Python (`~/miniforge3/envs/lf_b_dl/bin/python`) has no rclpy. This client speaks the
lockstep TCP protocol of `drive_core.py` (IDF2 frames in, IDC1 commands out) and feeds each
frame straight into the same `PerceptionStage`, `RulePlanner` and `ControlLoop` the ROS node
runs, so a closed loop needs no Docker / relay. One command per received frame, zero sleep.

    ~/miniforge3/envs/lf_b_dl/bin/python experiments/isaac/direct_follower_client.py \
        --port 18990 --params experiments/isaac/params/v10_hill_pathmap.yaml --split

`--split` mirrors the five-node split topology in-process: the perception stage writes a
`codec.FrameSink`, `make_frame` -> `apply_frame` feeds a raw map, `make_patch` -> `paste_patch`
feeds the path-map node, `make_refined_patch` -> `paste_patch` feeds the planning mirror, and
the planner runs against that mirror.
"""
import argparse
import json
import math
import os
import socket
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
# the script is run from anywhere: drive_core lives next to it, line_follower under src/
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / 'src' / 'line_follower'))

import cv2

from drive_core import Command, HEIGHT, WIDTH, receive_frame, send_command  # noqa: E402

import line_follower.node_core as node_core  # noqa: E402
from line_follower import line_map, restore  # noqa: E402
from line_follower.control import make_controller  # noqa: E402
from line_follower.node_core import ControlLoop, PoseEstimator, declare_follower_parameters, log_settings  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402
from line_follower.perception.stage import PerceptionStage  # noqa: E402
from line_follower.planning import make_planner  # noqa: E402
from line_follower.split import codec  # noqa: E402
from line_follower.split.params import to_all_nodes  # noqa: E402

DEFAULT_PARAMS = REPO / 'src' / 'line_follower' / 'config' / 'rule.yaml'


# ---- ROS-free substitutes --------------------------------------------------------------
class _DummyDescriptor:
    """Stands in for ParameterDescriptor / FloatingPointRange (never read here)."""

    def __init__(self, *args, **kwargs):
        pass


class _Twist:
    """Minimal geometry_msgs/Twist: ControlLoop constructs and fills it."""

    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


# node_core keeps the math importable without ROS; supply the few message types it constructs.
if node_core.Twist is None:
    node_core.Twist = _Twist
if node_core.ParameterDescriptor is None:
    node_core.ParameterDescriptor = _DummyDescriptor
if node_core.FloatingPointRange is None:
    node_core.FloatingPointRange = _DummyDescriptor


class HostLogger:
    def __init__(self, debug=False):
        self.debug_enabled = debug

    def _p(self, level, msg):
        print(f'[{level}] {msg}', flush=True)

    def info(self, msg):
        self._p('info', msg)

    def warn(self, msg):
        self._p('warn', msg)

    def warning(self, msg):
        self._p('warn', msg)

    def error(self, msg):
        self._p('error', msg)

    def debug(self, msg):
        if self.debug_enabled:
            self._p('debug', msg)


class HostClock:
    def __init__(self):
        self.nanoseconds = 0

    def now(self):
        return SimpleNamespace(nanoseconds=self.nanoseconds)


class CommandSink:
    """Stands in for node.cmd_pub: remembers the last Twist ControlLoop published."""

    def __init__(self):
        self.v = 0.0
        self.w = 0.0

    def publish(self, cmd):
        linear = getattr(cmd, 'linear', None)
        angular = getattr(cmd, 'angular', None)
        self.v = float(linear.x) if linear is not None else 0.0
        self.w = float(angular.z) if angular is not None else 0.0


class HostNode(PoseEstimator, ControlLoop):
    """The piece of rclpy the follower uses: parameters, clock, logger and the command sink."""

    def __init__(self, params, name='follower_node'):
        self._params = dict(params)
        self._declared = set()
        self._name = name
        self._clock = HostClock()
        self._logger = HostLogger(debug=bool(os.environ.get('LF_DIRECT_DEBUG')))
        self._cmd = CommandSink()
        self.cmd_pub = self._cmd

    def declare_parameter(self, name, default=None, descriptor=None):
        self._declared.add(name)
        if name not in self._params:
            self._params[name] = default
        return SimpleNamespace(value=self._params[name])

    def get_parameter(self, name):
        if name not in self._params:
            raise KeyError(f"parameter '{name}' is not declared")
        return SimpleNamespace(value=self._params[name])

    def has_parameter(self, name):
        return name in self._params

    def set_stamp(self, nanoseconds):
        self._clock.nanoseconds = int(nanoseconds)

    def get_clock(self):
        return self._clock

    def get_logger(self):
        return self._logger

    def get_name(self):
        return self._name

    def prune(self):
        planner = getattr(self, 'planner', None)
        if planner is not None:
            planner.prune()


# ---- parameters -------------------------------------------------------------------------
def load_parameter_files(paths):
    """Merge follower_node / ** ros__parameters from the YAMLs, later files overriding earlier."""
    merged = {}
    for path in paths:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        params = to_all_nodes(data).get('/**', {}).get('ros__parameters', {}) or {}
        merged.update(params)
    return merged


def make_map(node, name):
    """PerceptionStage.make_map() as if this shim were the split node `name`."""
    old = node._name
    node._name = name
    try:
        return PerceptionStage.make_map(node)
    finally:
        node._name = old


def build_node(params, split_mode):
    node = HostNode(params)
    declare_follower_parameters(node)
    gp = node.get_parameter
    if split_mode:
        # split/common.py: unsupported single-node options off
        if gp('scan_match').value:
            node._params['scan_match'] = False
            node.get_logger().warning('scan_match is not supported in split mode: ignored')
        if gp('restore_mode').value == 'map':
            node._params['restore_mode'] = 'path'
            node.get_logger().warning("restore_mode 'map' is not supported in split mode: using 'path'")

    node.map = codec.FrameSink() if split_mode else make_map(node, 'follower_node')
    node.init_pose_state()      # pose, hist, imu, pitch_f, travel, rocking, v_cmd / w_cmd
    node.path = []
    node.path_end = 'open'
    node.t_point = None
    node.init_control_state()   # done, blind, last_t
    node.last_obstacle = None
    node.last_observation = None
    node.slope_state = 'flat'
    node.perception = make_perception(gp('perception').value, node)
    line_map.WIDE_TURNS = bool(gp('trace_wide').value)
    rpath = gp('restore_model').value
    node.restorer = restore.load(rpath) if rpath else None
    if rpath and node.restorer is None:
        node.get_logger().warning(f'restore_model not found: {rpath}')
    node.perception_stage = PerceptionStage(node)
    node.planner = make_planner(gp('planner').value, node)
    node.controller = make_controller(gp('controller').value, node)
    return node


def build_split_maps(node):
    """The LineMaps of map_node / path_map_node / planning_node (use_path_map_node honoured)."""
    maps = {'map': make_map(node, 'map_node'), 'path': None, 'plan': make_map(node, 'planning_node')}
    if bool(node.get_parameter('map_path_map').value):
        maps['path'] = make_map(node, 'path_map_node')
    return maps


# ---- messages ---------------------------------------------------------------------------
def stamp_of(nanoseconds):
    sec, nsec = divmod(int(nanoseconds), 1_000_000_000)
    return SimpleNamespace(sec=sec, nanosec=nsec)


def make_imu(frame):
    q = SimpleNamespace(x=frame.imu_q[0], y=frame.imu_q[1], z=frame.imu_q[2], w=frame.imu_q[3])
    omega = SimpleNamespace(x=frame.angular_velocity[0], y=frame.angular_velocity[1],
                            z=frame.angular_velocity[2])
    accel = SimpleNamespace(x=frame.acceleration[0], y=frame.acceleration[1],
                            z=frame.acceleration[2])
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp_of(frame.stamp_ns), frame_id='imu_link'),
                           orientation=q, angular_velocity=omega, linear_acceleration=accel)


def make_odom(frame):
    p = SimpleNamespace(x=frame.position[0], y=frame.position[1], z=frame.position[2])
    q = SimpleNamespace(x=frame.odom_q[0], y=frame.odom_q[1], z=frame.odom_q[2], w=frame.odom_q[3])
    pose = SimpleNamespace(pose=SimpleNamespace(position=p, orientation=q))
    twist = SimpleNamespace(
        twist=SimpleNamespace(linear=SimpleNamespace(x=frame.twist.v, y=0.0, z=0.0),
                              angular=SimpleNamespace(x=0.0, y=0.0, z=frame.twist.w)))
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp_of(frame.stamp_ns), frame_id='odom'),
                           pose=pose, twist=twist)


def make_image(frame):
    rgb = np.frombuffer(frame.rgb, np.uint8).reshape(HEIGHT, WIDTH, 3)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp_of(frame.stamp_ns),
                                                  frame_id='camera_rgb_frame'),
                           height=HEIGHT, width=WIDTH, encoding='bgr8',
                           step=WIDTH * 3, data=bgr.tobytes())


# ---- the split codec path ---------------------------------------------------------------
def split_update(node, sink, maps, stamp_ns):
    """perception_node -> map_node -> (path_map_node) -> planning_node, one frame."""
    obs = node.last_observation
    ts = stamp_ns * 1e-9
    frame = codec.make_frame(sink, node.pose_at(ts), obs.pitch if obs is not None else None,
                             node.pitch_f, getattr(node, 'elev', 0.0), node.travel, node.slope_state)
    rect = codec.apply_frame(maps['map'], frame)
    if maps['path'] is not None:
        touched = codec.paste_patch(maps['path'], codec.make_patch(maps['map'], rect))
        codec.paste_patch(maps['plan'], codec.make_refined_patch(maps['path'], touched))
    else:
        codec.paste_patch(maps['plan'], codec.make_patch(maps['map'], rect))


# ---- TCP client -------------------------------------------------------------------------
def connect(host, port, deadline):
    while True:
        try:
            peer = socket.create_connection((host, port), timeout=2)
        except (ConnectionRefusedError, TimeoutError):
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.2)
        else:
            peer.settimeout(float(os.environ.get('ISAAC_RELAY_TIMEOUT', '120')))
            peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return peer


def run(peer, node, args, maps, stats):
    sink = node.map if args.split else None
    while True:
        frame = receive_frame(peer)

        # 1) sensor state at the capture instant
        node.set_stamp(frame.stamp_ns)
        node.on_imu(make_imu(frame))
        node.on_odom(make_odom(frame))

        # 2) perception -> map
        t0 = time.perf_counter()
        used = node.perception_stage.process(make_image(frame))
        stats['perc'].append(time.perf_counter() - t0)
        if used and node.get_parameter('restore_mode').value == 'map':
            node.perception_stage.complete_map()

        # 3) planning (+ the split codec) once per camera frame
        if used:
            if args.split:
                t_map = time.perf_counter()
                split_update(node, sink, maps, frame.stamp_ns)
                stats['map'].append(time.perf_counter() - t_map)
                node.map = maps['plan']
            t_plan = time.perf_counter()
            node.planner.replan()
            stats['plan'].append(time.perf_counter() - t_plan)
            if args.split:
                node.map = sink

        # 4) control tick, then the command for this frame
        node.control()
        v, w = node._cmd.v, node._cmd.w
        if node.done:
            v = w = 0.0
        send_command(peer, frame.tick, Command(float(v), float(w)))
        stats['ticks'] += 1
        stats['v_sum'] += v


def summarize(stats):
    ticks = stats['ticks']
    mean = lambda values: (sum(values) / len(values) * 1e3) if values else 0.0
    return {
        'ticks': ticks,
        'v_mean': stats['v_sum'] / ticks if ticks else 0.0,
        'perc_ms_mean': mean(stats['perc']),
        'map_ms_mean': mean(stats['map']),
        'plan_ms_mean': mean(stats['plan']),
        'split': stats['split'],
        'params': stats['params'],
    }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=18990)
    parser.add_argument('--startup-seconds', type=float, default=900.0)
    parser.add_argument('--params', action='append', default=None,
                        help='YAML overlay(s), applied in order (default: config/rule.yaml)')
    parser.add_argument('--start-hold', type=float, default=0.0,
                        help='override start_hold_s (default 0: drive immediately)')
    parser.add_argument('--split', action='store_true',
                        help='exercise the split.codec five-node map/planning path')
    parser.add_argument('--perception-log', default=None,
                        help='directory for per-frame perception_log')
    parser.add_argument('--stats-json', default=None, help='write a run summary JSON here')
    args = parser.parse_args(argv)
    if not 0 < args.port < 65536 or not math.isfinite(args.startup_seconds) or args.startup_seconds <= 0:
        parser.error('invalid port or startup timeout')
    return args


def main(argv=None):
    args = parse_args(argv)
    paths = [str(p) for p in (args.params or [str(DEFAULT_PARAMS)])]
    loaded = load_parameter_files(paths)
    if args.perception_log:
        loaded['perception_log'] = str(args.perception_log)
    node = build_node(loaded, args.split)
    node._params['start_hold_s'] = float(args.start_hold)
    maps = build_split_maps(node) if args.split else None
    node.get_logger().info(
        f"line follower direct client (perception={node.get_parameter('perception').value}, "
        f"split={args.split}, params={len(paths)})")
    log_settings(node)

    stats = {'ticks': 0, 'v_sum': 0.0, 'perc': [], 'map': [], 'plan': [],
             'split': bool(args.split), 'params': paths}
    try:
        deadline = time.monotonic() + args.startup_seconds
        with connect(args.host, args.port, deadline) as peer:
            node.get_logger().info(f'Connected to Isaac at {args.host}:{args.port}')
            run(peer, node, args, maps, stats)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        log = getattr(getattr(node, 'perception_stage', None), 'log', None)
        if log is not None:
            log.flush()
        summary = summarize(stats)
        if args.stats_json:
            with open(args.stats_json, 'w') as f:
                json.dump(summary, f, indent=2)
        print(f"direct follower: ticks={summary['ticks']} v_mean={summary['v_mean']:.3f} m/s "
              f"perc={summary['perc_ms_mean']:.2f} ms map={summary['map_ms_mean']:.2f} ms "
              f"plan={summary['plan_ms_mean']:.2f} ms split={summary['split']}", flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
