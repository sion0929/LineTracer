#!/usr/bin/env python3
"""Per-frame cost of the runtime lens-distortion remap (640x480, 1000 runs).

The runtime (vision.undistort) builds the maps once and calls cv2.remap on the full camera
frame every frame, before the ROI crop. This script does the same with a synthetic image and
the 12-05 calibration; it needs only numpy and cv2, imports no ROS or repository code, writes
no files, takes no arguments, and finishes in a few seconds.

Run: <python> experiments/real_calib_commit/bench_undistort.py
"""
import time

import numpy as np
import cv2

W, H = 640, 480
FX, CX, CY = 499.60165, 318.08724, 250.93945
DIST = np.array([0.150301, -0.263672, -0.000922, 0.001680, 0.0], np.float64)
K = np.array([[FX, 0.0, CX], [0.0, FX, CY], [0.0, 0.0, 1.0]], np.float64)


def main():
    image = np.random.default_rng(0).integers(0, 256, (H, W), dtype=np.uint8)
    mapx, mapy = cv2.initUndistortRectifyMap(K, DIST, None, K, (W, H), cv2.CV_16SC2)
    for _ in range(20):
        cv2.remap(image, mapx, mapy, interpolation=cv2.INTER_LINEAR)
    times = np.empty(1000)
    for i in range(1000):
        t0 = time.perf_counter()
        cv2.remap(image, mapx, mapy, interpolation=cv2.INTER_LINEAR)
        times[i] = (time.perf_counter() - t0) * 1e3
    print(f'remap median {np.median(times):.3f} ms / p95 {np.percentile(times, 95):.3f} ms '
          f'(full {W}x{H} frame, 1000 runs)')


if __name__ == '__main__':
    main()
