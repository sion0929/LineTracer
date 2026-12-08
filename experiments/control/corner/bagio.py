#!/usr/bin/env python3
"""Run bag (ros2 bag, mcap) -> compact pickle of the control-relevant topics (dev tool, needs ROS sourced).

  source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash     # line_follower_interfaces
  python3 experiments/control/corner/bagio.py /media/a/외장/bag/P6_04 ~/lf_ctrl_corner/data/P6_04.pkl

Keys: odom (rx, stamp, x, y, yaw, v, w), cmd (rx, v, w), pose (rx, stamp, x, y, yaw, travel, pitch_f),
imu (rx, wz, ax, ay), paths [(rx, Nx2 points odom, end_state, t_point|None)],
maps [(rx, res, w, h, origin_x, origin_y, int8 grid)]. Images are skipped. Keep the output out of git (R10).
"""
import pickle
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = ['/odom', '/cmd_vel', '/lf/pose', '/lf/path', '/imu', '/lf/map']


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    cls = {t: get_message(types[t]) for t in TOPICS if t in types}
    odom, cmd, pose, paths, imu, maps = [], [], [], [], [], []
    while r.has_next():
        t, data, ts = r.read_next()
        m = deserialize_message(data, cls[t])
        ts *= 1e-9
        if t == '/odom':
            p = m.pose.pose
            q = p.orientation
            yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            odom.append((ts, stamp(m.header), p.position.x, p.position.y, yaw, m.twist.twist.linear.x,
                         m.twist.twist.angular.z))
        elif t == '/cmd_vel':
            cmd.append((ts, m.linear.x, m.angular.z))
        elif t == '/lf/pose':
            pose.append((ts, stamp(m.header), m.x, m.y, m.yaw, m.travel, m.pitch_f))
        elif t == '/lf/path':
            paths.append((ts, np.array([(p.x, p.y) for p in m.points], np.float32).reshape(-1, 2), m.end_state,
                          (m.t_point.x, m.t_point.y) if m.has_t_point else None))
        elif t == '/imu':
            imu.append((ts, m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y))
        elif t == '/lf/map':
            i = m.info
            maps.append((ts, i.resolution, i.width, i.height, i.origin.position.x, i.origin.position.y,
                         np.array(m.data, np.int8).reshape(i.height, i.width)))
    return dict(odom=np.array(odom), cmd=np.array(cmd), pose=np.array(pose), imu=np.array(imu), paths=paths,
                maps=maps, bag=bag)


if __name__ == '__main__':
    res = read(sys.argv[1])
    with open(sys.argv[2], 'wb') as f:
        pickle.dump(res, f)
    print(sys.argv[1], {k: len(v) for k, v in res.items() if hasattr(v, '__len__') and k != 'bag'})
