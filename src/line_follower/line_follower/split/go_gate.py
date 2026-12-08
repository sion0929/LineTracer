"""Start gate for field runs (robot.launch.py wait_go:=true): the robot moves only after a 'go' command.

The sensing nodes (camera, base, perception, map) start with the launch as usual. This node holds the
two nodes that can move the robot (planning_node, control_node) back until

  1. the robot has stood still for min_ready seconds (perception measures the IMU rest pitch), and
     /odom, /imu, /camera/image_raw and /lf/pose are all fresh  ->  logs '준비완료 READY' once, then
  2. someone calls the go service:   ros2 service call /lf/go std_srvs/srv/Trigger

and only then starts planning_node + control_node with the same parameter files the launch would use
(start_hold_s 0, so they drive at once). /lf/stop (std_srvs/Trigger) stops them and sends zero /cmd_vel
for 1 s; the gate does the same when one of them exits or when the gate itself shuts down. /lf/stop is a
software stop, not a physical E-STOP. Field tool only: rule R3 (start 20 s after launch) is the default
launch path (wait_go:=false).

Parameters: params (comma-separated parameter files for the two nodes), min_ready [s], nice (0 = off,
else planning_node runs under 'nice -n N', like robot.launch heavy_nice).
"""
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from line_follower_interfaces.msg import LfPose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from std_srvs.srv import Trigger

from .common import POSE_QOS, TOPIC_POSE
from .params import write_all_nodes

MOVERS = ('planning_node', 'control_node')
FRESH_S = 1.0


class GoGate(Node):
    def __init__(self):
        super().__init__('go_gate')
        self.declare_parameter('params', '')
        self.declare_parameter('min_ready', 8.0)
        self.declare_parameter('nice', 0)
        self.files = [f.strip() for f in self.get_parameter('params').value.split(',') if f.strip()]
        self.min_ready = float(self.get_parameter('min_ready').value)
        self.nice = int(self.get_parameter('nice').value)
        self.t_up = time.monotonic()
        self.seen = {}
        self.children = {}
        self.running = False
        self.ready_logged = False
        self.last_reason = None
        self.zero_until = 0.0
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        mark = lambda key: (lambda _m: self.seen.__setitem__(key, time.monotonic()))  # noqa: E731
        self.create_subscription(Odometry, '/odom', mark('/odom'), 10)
        self.create_subscription(Imu, '/imu', mark('/imu'), qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', mark('/camera/image_raw'), qos_profile_sensor_data)
        self.create_subscription(LfPose, TOPIC_POSE, mark(TOPIC_POSE), POSE_QOS)
        self.create_service(Trigger, '/lf/go', self.on_go)
        self.create_service(Trigger, '/lf/stop', self.on_stop)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'go gate up: planning + control wait for /lf/go (ready after {self.min_ready:.0f} s '
                               'standing still with fresh /odom /imu /camera/image_raw /lf/pose)')

    def not_ready_reason(self):
        if self.running:
            return 'already running (call /lf/stop first)'
        if any(p.poll() is None for p in self.children.values()):
            return 'previous run still stopping'
        wait = self.min_ready - (time.monotonic() - self.t_up)
        if wait > 0:
            return f'standing still for IMU rest calibration: {wait:.0f} s more'
        now = time.monotonic()
        stale = [k for k in ('/odom', '/imu', '/camera/image_raw', TOPIC_POSE)
                 if now - self.seen.get(k, -1e9) > FRESH_S]
        return f'no fresh {" ".join(stale)}' if stale else ''

    def on_go(self, _req, res):
        why = self.not_ready_reason()
        if why:
            res.success, res.message = False, f'not ready: {why}'
            self.get_logger().warn(f'GO refused: {why}')
            return res
        self.start()
        res.success, res.message = True, 'GO: planning_node + control_node started'
        return res

    def on_stop(self, _req, res):
        was = self.running
        self.stop('/lf/stop')
        res.success, res.message = True, 'stopped: zero /cmd_vel' + (', planning + control shut down' if was else '')
        return res

    def start(self):
        self.children = {}
        paths = list(self.files)
        live = os.environ.get('LF_LIVE_PARAMS', '')   # tuning GUI (lf_tune.py): re-read at every GO
        if live and os.path.isfile(live):
            paths.append(write_all_nodes(live))
            self.get_logger().info(f'live params: {live}')
        files = [a for f in paths for a in ('--params-file', f)]
        for n in MOVERS:
            cmd = ['ros2', 'run', 'line_follower', n, '--ros-args', '-r', f'__node:={n}', *files,
                   '-p', 'start_hold_s:=0.0', '-p', 'use_sim_time:=false']
            if self.nice > 0 and n == 'planning_node':
                cmd = ['nice', '-n', str(self.nice), *cmd]
            self.children[n] = subprocess.Popen(cmd, start_new_session=True)
        self.running = True
        self.get_logger().info('========== GO: planning_node + control_node started, the robot drives ==========')

    def stop(self, why):
        was = self.running
        self.running = False
        self.zero_until = time.monotonic() + 1.0
        self.cmd_pub.publish(Twist())
        for p in self.children.values():
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        if was:
            self.get_logger().warn(f'STOP ({why}): zero /cmd_vel, planning + control shut down')
            self.ready_logged = False

    def reap(self, timeout=3.0):
        t = time.monotonic()
        for p in self.children.values():
            while p.poll() is None and time.monotonic() - t < timeout:
                time.sleep(0.05)
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

    def tick(self):
        if time.monotonic() < self.zero_until:
            self.cmd_pub.publish(Twist())
        if self.running:
            dead = [n for n, p in self.children.items() if p.poll() is not None]
            if dead:
                self.stop(f'{", ".join(dead)} exited')
            return
        why = self.not_ready_reason()
        if not why and not self.ready_logged:
            self.ready_logged = True
            self.get_logger().info('==================== 준비완료 READY ====================')
            self.get_logger().info('출발:  ros2 service call /lf/go std_srvs/srv/Trigger   (정지: /lf/stop)')
        elif why and why != self.last_reason and not why.startswith('standing still'):
            self.get_logger().info(f'waiting: {why}')
        self.last_reason = why


def main():
    rclpy.init()
    gate = GoGate()
    try:
        rclpy.spin(gate)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        gate.stop('gate shutting down')
        for _ in range(5):
            try:
                gate.cmd_pub.publish(Twist())
            except Exception:
                break
            time.sleep(0.02)
        gate.reap()


if __name__ == '__main__':
    main()
