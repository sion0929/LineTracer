"""Dev-only adapter: line_follower topics -> GcsSnapshot / MissionState (view and record only).

main's `ros2 launch line_follower line_follower.launch.py` runs no mission_manager, so the GCS
window and recorder would see nothing. This node listens to what that runtime publishes
(/lf/pose, or /odom when odom_fallback is set, /lf/path, /lf/local_path, /cmd_vel, /lf/control/status) and publishes the
two messages the existing GCS pipeline expects. It never publishes /cmd_vel or any command and
never calls a service. Path status, candidates, safety and perception status are not measured by
this runtime: they are listed in `stale_sources` so the window shows them as unavailable.

The conversion logic is in `AdapterCore` and the plain functions; the node only moves data.
"""
import math
import re
import signal
import threading
import time
from datetime import datetime, timezone

STATUS_STATE = re.compile(r'\bstate=(\S+)')
ROBOT_FRAMES = ('base_link',)
# Nothing in this runtime measures these; display_snapshot() shows 'STALE: <name>'.
NOT_AVAILABLE = ('candidates', 'safety_status', 'perception_status')


def tick_period(rate_hz):
    return 1./max(.1, float(rate_hz))


def yaw_to_quaternion(yaw):
    return 0., 0., math.sin(yaw/2.), math.cos(yaw/2.)


def quaternion_to_yaw(x, y, z, w):
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def base_to_odom(points, pose):
    """Transform (x, y, ...) tuples from the robot frame into odom with pose (x, y, yaw)."""
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(px + c*p[0] - s*p[1], py + s*p[0] + c*p[1], *p[2:]) for p in points]


class AdapterCore:
    """All state and decisions, with an explicit `now` (steady seconds) so tests need no ROS."""

    def __init__(self, start, stale_sec=1., move_eps=.005, stop_sec=5., utc_now=None, odom_fallback=False,
                 transform_pose_max_age=.2):
        self.start, self.stale_sec = start, stale_sec
        self.odom_fallback = odom_fallback
        self.transform_pose_max_age = transform_pose_max_age
        self.move_eps, self.stop_sec = move_eps, stop_sec
        self.utc_now = utc_now or (lambda: datetime.now(timezone.utc))
        self.lf_pose = self.odom_pose = None      # (t, (x, y, yaw))
        self.lf_path = None                       # (t, [(x, y), ...])
        self.local = None                         # (t, [(x, y, source, conf, unc)], speed_limit, mode)
        self.cmd = None                           # (t, v, w)
        self.status = None                        # (t, text)
        self.state, self.run_id = 'STARTUP_WAIT', ''
        self.last_move = None
        self.reason = 'waiting for the first /cmd_vel'
        self.transitions = []                     # (state, drive_enabled, reason) since last drain
        self.dropped_local = 0

    # ---- inputs ------------------------------------------------------------------------------
    def on_lf_pose(self, x, y, yaw, now):
        self.lf_pose = (now, (x, y, yaw))

    def on_odom(self, x, y, yaw, now):
        self.odom_pose = (now, (x, y, yaw))

    def on_lf_path(self, points, now):
        self.lf_path = (now, [(p[0], p[1]) for p in points])

    def on_local_path(self, points, frame_id, speed_limit, mode, now):
        """points: (x, y, source, confidence, uncertainty). Stored in odom. A robot-frame path needs a
        pose no older than transform_pose_max_age (else it would be off by about v * dt): dropped.
        Returns True when the message was kept, False when it was dropped."""
        if frame_id == 'odom':
            odom = list(points)
        elif frame_id in ROBOT_FRAMES:
            pose = self.pose(now, self.transform_pose_max_age)[0]
            if pose is None:
                self.dropped_local += 1
                return False
            odom = base_to_odom(points, pose)
        else:
            self.dropped_local += 1
            return False
        self.local = (now, odom, speed_limit, mode)
        return True

    def on_cmd(self, v, w, now):
        self.cmd = (now, v, w)
        self.update(now)

    def on_status(self, text, now):
        self.status = (now, text)

    # ---- helpers -----------------------------------------------------------------------------
    def fresh(self, item, now):
        return item is not None and now - item[0] <= self.stale_sec

    def pose(self, now, max_age=None):
        """(pose, source): /lf/pose while fresh; a fresh /odom pose only with odom_fallback; else (None, None).
        max_age replaces stale_sec as the freshness limit."""
        limit = self.stale_sec if max_age is None else max_age
        if self.lf_pose is not None and now - self.lf_pose[0] <= limit:
            return self.lf_pose[1], 'lf_pose'
        if self.odom_fallback and self.odom_pose is not None and now - self.odom_pose[0] <= limit:
            return self.odom_pose[1], 'odom'
        return None, None

    def status_state(self, now):
        if self.fresh(self.status, now):
            found = STATUS_STATE.search(self.status[1])
            return found.group(1) if found else None
        return None

    # ---- mission state machine -----------------------------------------------------------------
    def moving(self, now):
        # A command that stopped arriving counts as zero.
        return self.fresh(self.cmd, now) and (abs(self.cmd[1]) > self.move_eps or abs(self.cmd[2]) > self.move_eps)

    def update(self, now):
        if self.moving(now):
            self.last_move = now
        was = self.state
        if self.moving(now) and self.state != 'RUNNING':
            if not self.run_id:
                self.run_id = 'lf-' + self.utc_now().strftime('%Y%m%d-%H%M%S')
            self.state = 'RUNNING'
        elif (self.state == 'RUNNING' and not self.moving(now) and
              now - (self.last_move if self.last_move is not None else now) >= self.stop_sec):
            self.state = 'STOPPED'
            self.reason = f'stopped: /cmd_vel zero or absent for {self.stop_sec:g} s'
        if self.state == 'RUNNING':
            _, v, w = self.cmd
            self.reason = f'v {v:.2f} m/s · ω {w:+.2f} rad/s'
            token = self.status_state(now)
            if token:
                self.reason += f' · state={token}'
        if self.state != was:
            self.transitions.append((self.state, self.state == 'RUNNING', self.reason))

    def mission(self, now):
        self.update(now)
        return {'state': self.state, 'drive_enabled': self.state == 'RUNNING', 'reason': self.reason,
                'run_id': self.run_id, 'elapsed': now - self.start}

    def drain_transitions(self):
        out, self.transitions = self.transitions, []
        return out

    # ---- snapshot content ----------------------------------------------------------------------
    def view(self, now):
        pose, source = self.pose(now)
        stale = list(NOT_AVAILABLE)
        if pose is None:
            stale.append('pose')
        observed = self.lf_path[1] if self.fresh(self.lf_path, now) else None
        if observed is None:
            stale.append('observed_graph')
        local = self.local if self.fresh(self.local, now) and self.local[1] else None   # empty = missing
        if local is None:
            stale += ['selected_path', 'path_status']
        return {'pose': pose, 'pose_source': source, 'observed': observed,
                'planned': local[1] if local else None,
                'speed_limit': local[2] if local else 0., 'mode': local[3] if local else None,
                'stale_sources': sorted(stale)}


# ---- ROS message building -----------------------------------------------------------------------
def build_mission(core, now, stamp):
    from line_follower_interfaces.msg import MissionState
    data = core.mission(now)
    msg = MissionState()
    msg.header.stamp = stamp
    msg.header.frame_id = 'odom'
    msg.state = getattr(MissionState, data['state'])
    msg.drive_enabled, msg.reason, msg.run_id = data['drive_enabled'], data['reason'], data['run_id']
    msg.elapsed_since_start = float(data['elapsed'])
    return msg


def build_snapshot(core, now, stamp):
    from line_follower_interfaces.msg import (GcsSnapshot, LineSegment, MissionState,
                                              PathPoint, PathStatus)
    mission = build_mission(core, now, stamp)
    view = core.view(now)
    msg = GcsSnapshot()
    msg.header.stamp = stamp
    msg.header.frame_id = 'odom'
    msg.mission = mission
    for state, drive, reason in core.drain_transitions():
        event = MissionState()
        event.header.stamp = stamp
        event.state, event.drive_enabled, event.reason, event.run_id = getattr(MissionState, state), drive, reason, mission.run_id
        msg.mission_events.append(event)
    if view['pose'] is not None:
        x, y, yaw = view['pose']
        msg.pose_valid = True
        msg.robot_pose.position.x, msg.robot_pose.position.y = float(x), float(y)
        (msg.robot_pose.orientation.x, msg.robot_pose.orientation.y,
         msg.robot_pose.orientation.z, msg.robot_pose.orientation.w) = yaw_to_quaternion(yaw)
    msg.observed_graph.header.stamp = stamp
    msg.observed_graph.header.frame_id = 'odom'
    if view['observed']:
        segment = LineSegment()
        segment.id = 1
        for x, y in view['observed']:
            point = PathPoint()
            point.x, point.y, point.source = float(x), float(y), PathPoint.SOURCE_OBSERVED
            segment.points.append(point)
        msg.observed_graph.segments.append(segment)
    msg.selected_path.header.stamp = stamp
    msg.selected_path.header.frame_id = 'odom'
    if view['planned']:
        msg.path_valid = True
        for x, y, source, conf, unc in view['planned']:
            point = PathPoint()
            point.x, point.y, point.source = float(x), float(y), int(source)
            point.confidence, point.uncertainty = float(conf), float(unc)
            msg.selected_path.points.append(point)
        msg.selected_path.speed_limit = float(view['speed_limit'])
        msg.path_status.header.stamp = stamp
        msg.path_status.valid = True
        msg.path_status.mode.value = int(view['mode'])
        msg.path_status.detail = 'mode taken from /lf/local_path'
    else:
        msg.path_status.detail = 'not available: no fresh /lf/local_path'
    msg.safety_status.header.stamp = stamp
    msg.safety_status.stop_reason = 'not available in the line_follower runtime'
    msg.perception_status.detail = 'not available in the line_follower runtime'
    msg.stale_sources = view['stale_sources']
    return msg


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from line_follower_interfaces.msg import GcsSnapshot, LfPose, LinePath, LocalPath, MissionState

    # Best-effort subscribers receive from both reliable and best-effort publishers.
    best_effort = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                             reliability=ReliabilityPolicy.BEST_EFFORT)

    class LfAdapter(Node):
        def __init__(self):
            super().__init__('lf_gcs_adapter')
            self.core = AdapterCore(time.monotonic(), self.declare_parameter('stale_sec', 1.).value,
                                    self.declare_parameter('move_eps', .005).value,
                                    self.declare_parameter('stop_sec', 5.).value,
                                    odom_fallback=self.declare_parameter('odom_fallback', False).value,
                                    transform_pose_max_age=self.declare_parameter('transform_pose_max_age', .2).value)
            period = tick_period(self.declare_parameter('rate_hz', 3.).value)
            self.snapshot_pub = self.create_publisher(GcsSnapshot, '/mission/gcs_snapshot', 10)
            self.state_pub = self.create_publisher(MissionState, '/mission/state', 10)
            self.create_subscription(LfPose, '/lf/pose', self.on_lf_pose, best_effort)
            if self.core.odom_fallback:
                self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
            self.create_subscription(LinePath, '/lf/path', self.on_lf_path, best_effort)
            self.create_subscription(LocalPath, '/lf/local_path', self.on_local_path, best_effort)
            self.create_subscription(Twist, '/cmd_vel', self.on_cmd, best_effort)
            self.create_subscription(String, '/lf/control/status', self.on_status, best_effort)
            self.create_timer(period, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def on_lf_pose(self, m):
            self.core.on_lf_pose(m.x, m.y, m.yaw, time.monotonic())

        def on_odom(self, m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            self.core.on_odom(p.x, p.y, quaternion_to_yaw(q.x, q.y, q.z, q.w), time.monotonic())

        def on_lf_path(self, m):
            self.core.on_lf_path([(p.x, p.y) for p in m.points], time.monotonic())

        def on_local_path(self, m):
            points = [(p.x, p.y, p.source, p.confidence, p.uncertainty) for p in m.points]
            if not self.core.on_local_path(points, m.header.frame_id, m.speed_limit, m.mode.value,
                                           time.monotonic()):
                self.get_logger().warning(f'/lf/local_path dropped (frame {m.header.frame_id!r} or pose too old)',
                                          throttle_duration_sec=5.)

        def on_cmd(self, m):
            self.core.on_cmd(m.linear.x, m.angular.z, time.monotonic())

        def on_status(self, m):
            self.core.on_status(m.data, time.monotonic())

        def tick(self):
            now, stamp = time.monotonic(), self.get_clock().now().to_msg()
            self.snapshot_pub.publish(build_snapshot(self.core, now, stamp))
            self.state_pub.publish(build_mission(self.core, now, stamp))

    stopped = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stopped.set())
    signal.signal(signal.SIGTERM, lambda *_: stopped.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LfAdapter()
    try:
        while rclpy.ok() and not stopped.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
