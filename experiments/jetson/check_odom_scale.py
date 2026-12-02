#!/usr/bin/env python3
"""Measure follower travel during a manually driven straight run."""
import argparse
import math
from pathlib import Path
import select
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    root = Path(__file__).resolve().parents[2]
    parser.add_argument('--params', type=Path, default=root / 'src/line_follower/config/robot.yaml')
    parser.add_argument('--distance', type=float, default=2.0, help='tape-measured axle travel [m]')
    args = parser.parse_args()
    if not math.isfinite(args.distance) or args.distance <= 0:
        parser.error('distance must be positive and finite')

    import rclpy
    import yaml
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from line_follower.node_core import PoseEstimator, declare_follower_parameters, wrap

    params = yaml.safe_load(args.params.read_text())['follower_node']['ros__parameters']

    class TravelCheck(Node, PoseEstimator):
        def __init__(self):
            # Overrides match robot.launch.py and keep the runtime parameter defaults.
            super().__init__('field_odom_check', parameter_overrides=[
                Parameter(k, value=v) for k, v in params.items()
            ])
            declare_follower_parameters(self)
            self.init_pose_state()
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
            self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)

    rclpy.init()
    node = TravelCheck()

    def wait_enter(prompt):
        print(prompt, flush=True)
        while not select.select([sys.stdin], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not sys.stdin.readline():
            raise ValueError('interactive input ended')
        # Drain the final stationary messages before taking the reading.
        deadline = time.monotonic() + 0.2
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        if not node.hist or not node.imu:
            raise ValueError('need /odom and /imu messages')
        now = node.get_clock().now().nanoseconds * 1e-9
        if (abs(now - node.hist[-1][0]) > 1.0 or abs(now - node.imu[-1][0]) > 1.0
                or not all(map(math.isfinite, (*node.pose, node.travel)))):
            raise ValueError('stale or invalid /odom or /imu')
        return node.travel, node.pose[2], getattr(node, 'slip_events', 0)

    try:
        start = wait_enter('Wait 20 s at rest, then press Enter at the axle start mark.')
        finish = wait_enter('Drive straight to the end mark and stop, then press Enter.')
        travel = finish[0] - start[0]
        if travel <= 0:
            raise ValueError('no positive travel measured')
        print(f'Follower travel {travel:.4f} m / measured {args.distance:.4f} m')
        print(f'odom scale (follower / physical): {travel / args.distance:.5f}')
        print(f'Heading change {math.degrees(wrap(finish[1] - start[1])):+.2f} deg, '
              f'IMU slip corrections {finish[2] - start[2]}')
    except ValueError as exc:
        parser.exit(1, f'FAIL: {exc}\n')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
