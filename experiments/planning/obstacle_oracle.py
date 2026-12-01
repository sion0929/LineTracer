#!/usr/bin/env python3
"""TEST HARNESS ONLY (uses simulator ground truth, R1: never in a competition run).

Stands in for a perception obstacle detector until perception provides one: publishes
line_follower_interfaces/ObstacleArray on /perception/obstacles (robot frame, 10 Hz) with the
boxes of the current bench map that lie in the camera's view (0.25-1.3 m ahead, |y| <= 0.8 m).
Robot pose from Gazebo truth (gz dynamic_pose), boxes from the map JSON next to the world SDF,
so the planner's obstacle input looks like a camera detector's (relative, no odometry drift).

Started by experiments/planning/run_judge_obs.py inside a bench run (ROS_LOG_DIR/../job.json
names the map). Args: --noise S adds Gaussian noise [m] to x / y; --view X_NEAR X_FAR Y_HALF.
"""
import argparse
import json
import math
import os
import random
import sys
import threading
import time
from pathlib import Path

import rclpy
from line_follower_interfaces.msg import Obstacle, ObstacleArray


def load_boxes(job_dir):
    job = json.loads((Path(job_dir) / 'job.json').read_text())
    sdf = Path(job['map'])
    meta = json.loads(sdf.with_suffix('.json').read_text())
    boxes = [(b['pose'][0], b['pose'][1], 0.5 * math.hypot(b['size'][0], b['size'][1]))
             for b in meta.get('obstacles', [])]
    return meta['world'], boxes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--noise', type=float, default=0.0)
    ap.add_argument('--view', type=float, nargs=3, default=(0.25, 1.3, 0.8))
    a = ap.parse_args()
    ros_log = os.environ.get('ROS_LOG_DIR')
    if not ros_log:
        print('obstacle_oracle: no ROS_LOG_DIR (not under bench)', file=sys.stderr)
        return
    world, boxes = load_boxes(Path(ros_log).parent)
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    truth = {}

    def on_pose(msg):
        for p in msg.pose:
            if p.name == 'turtlebot3_waffle_pi':
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                truth['pose'] = (p.position.x, p.position.y, yaw)
                break

    gz = GzNode()
    gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', on_pose)
    rclpy.init()
    node = rclpy.create_node('obstacle_oracle')
    pub = node.create_publisher(ObstacleArray, '/perception/obstacles', 10)
    parent = os.getppid()
    x_near, x_far, y_half = a.view
    node.get_logger().info(f'obstacle_oracle (TEST ONLY, ground truth): {len(boxes)} boxes on {world}')
    while rclpy.ok() and os.getppid() == parent:
        pose = truth.get('pose')
        msg = ObstacleArray()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.healthy = pose is not None
        if pose is not None:
            px, py, th = pose
            c, s = math.cos(th), math.sin(th)
            for bx, by, r in boxes:
                dx, dy = bx - px, by - py
                x, y = c * dx + s * dy, -s * dx + c * dy
                if x_near <= x <= x_far and abs(y) <= y_half:
                    o = Obstacle()
                    o.x = x + random.gauss(0, a.noise) if a.noise else x
                    o.y = y + random.gauss(0, a.noise) if a.noise else y
                    o.radius = r
                    o.confidence = 1.0
                    msg.obstacles.append(o)
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(0.1)


if __name__ == '__main__':
    main()
