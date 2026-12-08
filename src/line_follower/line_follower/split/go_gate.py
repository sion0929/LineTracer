"""Start gate for field runs (robot.launch.py wait_go:=true): the robot drives the moment you press Enter.

All split nodes start with the launch, control_node included. control_node runs with start_signal
true, so it publishes zero /cmd_vel until this gate sets /lf/drive (std_msgs/Bool, latched) to true.
Nothing has to start at GO, so the robot moves on the next 50 Hz control tick.

The gate says READY (a green banner, repeated every few seconds) once
  - /camera/image_raw, /odom, /imu and /lf/pose are all fresh,
  - control_node subscribes /lf/drive,
  - /lf/path is fresh and at least min_path_m long (the line ahead is seen),
  - with rest_pitch_auto: perception has had rest_imu_min IMU samples with the robot standing still
    (its IMU rest pitch / accelerometer residual is measured from these),
  - min_ready seconds have passed since the gate came up.

Keys in the launch terminal (read from /dev/tty, so this works under 'ros2 launch'):
  Enter     GO when READY. Before READY it is refused and the reasons are printed; it is never
            kept for later.
  f Enter   force GO when not READY (control_node must be up).
  s Enter   STOP: /lf/drive false, so control_node holds zero; the gate also sends zero /cmd_vel for
            0.5 s. Enter again drives on.
  Ctrl+C    ends the whole launch (every node sends zero /cmd_vel on the way out).
With no terminal (detached run) the same is done with services:
  ros2 service call /lf/go std_srvs/srv/Trigger   /   ros2 service call /lf/stop std_srvs/srv/Trigger
/lf/stop is a software stop, not a physical E-STOP. Field tool only: rule R3 (start 20 s after launch)
stays the default launch path (wait_go:=false).
"""
import queue
import sys
import termios
import threading
import time

import rclpy
import rclpy.executors
from geometry_msgs.msg import Twist
from line_follower_interfaces.msg import LfPose, LinePath
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from ..node_core import DRIVE_TOPIC, drive_qos
from .common import POSE_QOS, TOPIC_PATH, TOPIC_POSE
from .go_ready import GateConfig, GateState, not_ready, path_length

STILL_V, STILL_W = 0.01, 0.02     # odom twist below this = standing still [m/s, rad/s]
READY_HOLD_S = 1.0                # READY must last this long before the banner (no flicker)
REMIND_S = 5.0                    # READY banner again every REMIND_S until GO
WAIT_LOG_S = 3.0                  # 'waiting: ...' at most this often
GREEN, CYAN, YELLOW, RED, OFF = '\033[1;32m', '\033[1;36m', '\033[1;33m', '\033[1;31m', '\033[0m'


class GoGate(Node):
    def __init__(self):
        super().__init__('go_gate')
        self.declare_parameter('min_ready', 2.0)
        self.declare_parameter('rest_imu_min', 60)
        self.declare_parameter('min_path_m', 0.15)
        self.declare_parameter('rest_pitch_auto', False)   # from the same params files as perception
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = GateConfig(min_ready=float(gp('min_ready')), rest_imu_min=int(gp('rest_imu_min')),
                              rest_pitch_auto=bool(gp('rest_pitch_auto')), min_path_m=float(gp('min_path_m')))
        self.st = GateState(t_up=time.monotonic())
        self.color = sys.stdout.isatty()
        self.driving = False
        self.ready_since = None       # READY continuously since (monotonic)
        self.ready_shown = False      # the READY banner is up
        self.last_banner = 0.0
        self.last_wait = (None, 0.0)  # (reason keys, time) of the last 'waiting' line
        self.still = False
        self.moved_warned = False
        self.zero_until = 0.0
        self.cmds = queue.Queue()
        self.tty_fd = None

        self.drive_pub = self.create_publisher(Bool, DRIVE_TOPIC, drive_qos())
        self.drive_pub.publish(Bool(data=False))
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        # raw: only the arrival time is used, the 0.9 MB image is never deserialised
        self.create_subscription(Image, '/camera/image_raw', self.mark('/camera/image_raw'),
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(LfPose, TOPIC_POSE, self.mark(TOPIC_POSE), POSE_QOS)
        self.create_subscription(LinePath, TOPIC_PATH, self.on_path, POSE_QOS)
        self.create_service(Trigger, '/lf/go', self.on_go_srv)
        self.create_service(Trigger, '/lf/stop', self.on_stop_srv)
        self.create_timer(0.05, self.tick)
        threading.Thread(target=self.read_tty, daemon=True).start()
        rest = (f', IMU 정지 자세 {self.cfg.rest_imu_min}개' if self.cfg.rest_pitch_auto else '')
        self.get_logger().info(f'go gate up: 로봇은 엔터를 누를 때까지 서 있습니다 (READY 조건: 센서, '
                               f'control_node, 앞 선 {self.cfg.min_path_m:.2f} m{rest})')

    # ---- inputs -----------------------------------------------------------
    def mark(self, key):
        return lambda _msg: self.st.seen.__setitem__(key, time.monotonic())

    def on_odom(self, msg):
        self.st.seen['/odom'] = time.monotonic()
        tw = msg.twist.twist
        self.still = abs(tw.linear.x) < STILL_V and abs(tw.angular.z) < STILL_W
        if not self.still and not self.driving and not self.st.went and not self.moved_warned:
            self.moved_warned = True
            self.say(YELLOW, '로봇이 GO 전에 움직였습니다: perception의 IMU 정지 자세 측정이 이 순간 끝납니다 '
                             '(다시 재려면 launch를 다시 시작)', warn=True)

    def on_imu(self, _msg):
        self.st.seen['/imu'] = time.monotonic()
        if self.still and TOPIC_POSE in self.st.seen:      # perception is up and collecting
            self.st.still_imu += 1

    def on_path(self, msg):
        self.st.seen['/lf/path'] = time.monotonic()
        self.st.path_m = path_length([(p.x, p.y) for p in msg.points])

    def read_tty(self):
        try:
            f = open('/dev/tty', 'rb', buffering=0)
            self.tty_fd = f.fileno()
        except OSError as e:
            self.get_logger().warning(f'no terminal ({e}): GO with  ros2 service call /lf/go std_srvs/srv/Trigger')
            return
        while True:
            try:
                line = f.readline()
            except OSError:
                line = b''
            if not line:
                self.get_logger().warning('terminal closed: GO / STOP only via /lf/go, /lf/stop now')
                return
            self.cmds.put(line.decode(errors='ignore').strip().lower())

    # ---- GO / STOP ----------------------------------------------------------
    def go(self, force=False):
        """Returns (ok, message)."""
        if self.driving:
            return False, '이미 주행 중 (정지: s + 엔터)'
        why = not_ready(self.st, self.cfg, time.monotonic())
        if force:
            if not self.st.control_up:
                return False, '강제 출발 불가: control_node가 아직 안 떴습니다'
        elif why or not self.ready_shown:
            return False, ('아직 준비 안 됨: ' + ' / '.join(why or ['준비 확인 중'])
                           + '   (그래도 출발: f + 엔터)')
        self.drive_pub.publish(Bool(data=True))
        self.driving, self.st.went, self.ready_shown = True, True, False
        self.zero_until = 0.0
        note = ('  (강제: ' + ' / '.join(why) + ')') if force and why else ''
        self.say(CYAN, '=' * 60)
        self.say(CYAN, f'  출발 GO  -  주행 시작 (정지: s + 엔터, 종료: Ctrl+C){note}')
        self.say(CYAN, '=' * 60)
        return True, 'GO'

    def stop(self, why):
        was = self.driving
        self.driving = False
        self.drive_pub.publish(Bool(data=False))
        self.zero_until = time.monotonic() + 0.5
        self.cmd_pub.publish(Twist())
        self.ready_since, self.ready_shown = None, False
        if was:
            self.say(RED, f'정지 STOP ({why}): /cmd_vel 0. 다시 출발하려면 READY 뒤 엔터', warn=True)
        return was

    def on_go_srv(self, _req, res):
        res.success, res.message = self.go()
        if not res.success:
            self.say(YELLOW, f'GO 거절: {res.message}', warn=True)
        return res

    def on_stop_srv(self, _req, res):
        was = self.stop('/lf/stop')
        res.success, res.message = True, 'stopped' if was else 'was not driving: zero /cmd_vel sent'
        return res

    # ---- 20 Hz tick ---------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        if now < self.zero_until:
            self.cmd_pub.publish(Twist())
        self.st.control_up = self.drive_pub.get_subscription_count() > 0
        while not self.cmds.empty():
            self.command(self.cmds.get_nowait())
        if self.driving:
            if not self.st.control_up:
                self.stop('control_node가 사라짐')
            return
        why = not_ready(self.st, self.cfg, now)
        if why:
            if self.ready_shown:
                self.say(YELLOW, '준비 풀림: ' + ' / '.join(why), warn=True)
            self.ready_since, self.ready_shown = None, False
            keys = tuple(w.split(' ')[0] for w in why)
            if keys != self.last_wait[0] or now - self.last_wait[1] > WAIT_LOG_S:
                self.last_wait = (keys, now)
                self.get_logger().info('준비 중: ' + ' / '.join(why))
            return
        self.ready_since = self.ready_since or now
        if now - self.ready_since < READY_HOLD_S:
            return
        if not self.ready_shown:
            self.ready_shown = True
            self.flush_tty()          # Enter typed before READY must not start the robot
            self.banner()
        elif now - self.last_banner > REMIND_S:
            self.say(GREEN, f'준비 완료 READY  -  엔터를 누르면 바로 출발 (경로 {self.st.path_m:.2f} m)')
            self.last_banner = now

    def command(self, c):
        if c in ('', 'g', 'go'):
            ok, msg = self.go()
        elif c in ('f', 'force'):
            ok, msg = self.go(force=True)
        elif c in ('s', 'stop'):
            self.stop('s + 엔터')
            return
        else:
            ok, msg = False, f"'{c}'? 엔터 = 출발, f + 엔터 = 강제 출발, s + 엔터 = 정지, Ctrl+C = 종료"
        if not ok:
            self.say(YELLOW, msg, warn=True)

    def flush_tty(self):
        while not self.cmds.empty():
            self.cmds.get_nowait()
        if self.tty_fd is not None:
            try:
                termios.tcflush(self.tty_fd, termios.TCIFLUSH)
            except termios.error:
                pass

    def banner(self):
        rest = f', IMU 정지 자세 {self.st.still_imu}개' if self.cfg.rest_pitch_auto and not self.st.went else ''
        how = '엔터(Enter)를 누르면 바로 출발합니다' if self.tty_fd is not None else \
            '출발: ros2 service call /lf/go std_srvs/srv/Trigger'
        self.say(GREEN, '=' * 60)
        self.say(GREEN, f'  준비 완료 READY  -  {how}')
        self.say(GREEN, f'  (앞 경로 {self.st.path_m:.2f} m{rest})')
        self.say(GREEN, '=' * 60)
        self.last_banner = time.monotonic()

    def say(self, color, text, warn=False):
        msg = f'{color}{text}{OFF}' if self.color else text
        (self.get_logger().warning if warn else self.get_logger().info)(msg)


def main():
    rclpy.init()
    gate = GoGate()
    try:
        rclpy.spin(gate)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:                            # the context is already gone after SIGINT: best effort
            gate.drive_pub.publish(Bool(data=False))
            gate.cmd_pub.publish(Twist())
        except Exception:
            pass


if __name__ == '__main__':
    main()
