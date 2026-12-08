"""Host the package's real control code (node_core.ControlLoop + control.RuleController) outside ROS.

A MockNode declares every follower_node parameter with the package's own declare_follower_parameters(),
applies yaml overlays in launch order (robot.yaml, then extra_params, later wins), and runs
ControlLoop.control() on a simulated clock. Published /cmd_vel goes through the same
WheelLimitedPublisher the robot uses (wheel_limit). Planning is not run: node.path / path_end / t_point
come from a bag (open-loop replay) or from the simulator, and prune() is the planner's own prune.

Dev tool for the control team (experiments/, never imported by the package).
"""
import math
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
PKG = REPO / 'src' / 'line_follower'
if str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from line_follower import node_core                     # noqa: E402
from line_follower.control import make_controller       # noqa: E402
from line_follower.planning.rule import RulePlanner     # noqa: E402

CFG = PKG / 'config'
# P6_04 (2026-12-08 22:50, the last full lap): robot.launch.py mode:=split with these overlays.
P6_04_OVERLAYS = ['competition.yaml', 'real_board_a.yaml', 'speed_max_0p25.yaml', 'overlay_4th.yaml',
                  'overlay_shake_skip.yaml', 'overlay_speed_0p26.yaml']


class _Param:
    __slots__ = ('value',)

    def __init__(self, v):
        self.value = v


class _Logger:
    def __init__(self, sink):
        self.sink = sink

    def info(self, msg, **kw):
        self.sink.append(('I', msg))

    def warning(self, msg, **kw):
        self.sink.append(('W', msg))

    warn = warning

    def error(self, msg, **kw):
        self.sink.append(('E', msg))


class _Clock:
    def __init__(self, host):
        self.host = host

    def now(self):
        return type('T', (), {'nanoseconds': int(round(self.host.t * 1e9))})()


class _Capture:
    def __init__(self):
        self.last = None

    def publish(self, msg):
        self.last = (float(msg.linear.x), float(msg.angular.z))


def _flatten(d, prefix=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(_flatten(v, f'{prefix}{k}.'))
        else:
            out[f'{prefix}{k}'] = v
    return out


def load_overlays(files):
    """Merged follower_node parameters of robot.yaml + overlay files (bare names are looked up in config/)."""
    params = {}
    for f in ['robot.yaml', *files]:
        p = Path(f) if Path(f).is_file() else CFG / f
        doc = yaml.safe_load(open(p)) or {}
        for node in ('/**', 'follower_node'):
            params.update(_flatten((doc.get(node) or {}).get('ros__parameters') or {}))
    return params


class MockNode(node_core.ControlLoop, node_core.Frames):
    """Enough of control_node for ControlLoop.control() + RuleController."""

    def __init__(self, overlays=P6_04_OVERLAYS, override=None):
        self.t = 0.0
        self.params = {}
        node_core.declare_follower_parameters(self)
        for k, v in load_overlays(overlays).items():
            self.params[k] = _Param(v)
        for k, v in (override or {}).items():
            self.params[k] = _Param(v)
        self.log = []
        self._logger = _Logger(self.log)
        self._clock = _Clock(self)
        self.raw_pub = _Capture()
        self.cmd_pub = self.raw_pub
        self.pose = None
        self.travel = 0.0
        self.pitch_f = 0.0
        self.elev = 0.0
        self.rocking = False
        self.slope_state = 'flat'
        self.v_cmd = self.w_cmd = 0.0
        self.path = []
        self.path_end = 'open'
        self.t_point = None
        self.pose_rx = self.path_rx = None
        self.init_control_state()                # wraps cmd_pub in WheelLimitedPublisher (wheel_limit)
        self.controller = make_controller(self.params['controller'].value, self)
        self._pruner = type('P', (), {})()
        self._pruner.node = self

    # rclpy.Node surface used by the control code
    def declare_parameter(self, name, value=None, descriptor=None):
        self.params[name] = _Param(value)
        return self.params[name]

    def get_parameter(self, name):
        return self.params[name]

    def has_parameter(self, name):
        return name in self.params

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def prune(self):
        RulePlanner.prune(self._pruner)

    # host API
    def set_pose(self, x, y, yaw, travel, pitch_f=0.0):
        self.pose = (x, y, yaw)
        self.travel = travel
        self.pitch_f = pitch_f
        self.pose_rx = self.t

    def set_path(self, pts, end_state='open', t_point=None):
        self.path = [(float(p[0]), float(p[1])) for p in pts]
        self.path_end = end_state
        if t_point is not None and self.t_point is None:
            self.t_point = (float(t_point[0]), float(t_point[1]))
        self.path_rx = self.t

    def tick(self, t):
        """One 50 Hz control tick at time t -> (v_pub, w_pub) after the wheel limit, or None."""
        self.t = t
        self.raw_pub.last = None
        self.control()
        return self.raw_pub.last
