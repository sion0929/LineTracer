#!/usr/bin/env python3
"""Record /camera/image_raw to OUT_DIR/NNNNNN.jpg + stamps.txt (sim time of each kept frame).

Started by run_judge_cam.py next to the follower (same ROS domain / partition); exits with its
parent. Keeps every --every-th frame (default 2: 15 Hz from a 30 Hz camera).
"""
import os
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Rec(Node):
    def __init__(self, out, every):
        super().__init__('lf_cam_recorder', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.out, self.every, self.n, self.k = out, every, 0, 0
        out.mkdir(parents=True, exist_ok=True)
        self.stamps = open(out / 'stamps.txt', 'a')
        self.create_subscription(Image, '/camera/image_raw', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        self.n += 1
        if self.n % self.every:
            return
        a = np.frombuffer(msg.data, np.uint8)
        try:
            img = a.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        except ValueError:
            return
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]
        name = f'{self.k:06d}.jpg'
        cv2.imwrite(str(self.out / name), img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.stamps.write(f'{name} {t:.4f}\n')
        self.stamps.flush()
        self.k += 1


def main():
    out = Path(sys.argv[1])
    every = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    parent = os.getppid()

    def watch():
        while os.getppid() == parent:
            time.sleep(0.5)
        os._exit(0)
    threading.Thread(target=watch, daemon=True).start()
    rclpy.init()
    rclpy.spin(Rec(out, every))


if __name__ == '__main__':
    main()
