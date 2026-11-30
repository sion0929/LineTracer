#!/usr/bin/env python3
"""Day-1 sensor check on the real robot, standing still (docs/REAL_ROBOT_TEST.md 1.3 and the start
order). Run it with the camera and the base up and the follower NOT running, robot untouched:

    python3 experiments/jetson/day1_check.py [--seconds 20]

Prints each number with its pass rule:
- rates: /camera/image_raw ~30 Hz, /imu (unknown: 20-200 Hz all handled), /odom >= 20 Hz
- IMU at rest: pitch mean (the rest pitch; Isaac/Gazebo default 0.33 deg), std (information only: the
  still std does not show driving vibration, so camera_pitch_source stays lowpass until the
  straight-drive bag), accelerometer residual a_x - g sin(pitch) (|.| < 0.2 m/s^2), yaw drift (deg/min),
  and the number of rest samples the node will keep (>= 200)
- camera: mean grey level (aim 80-180) and banding: the 120 Hz lamp-flicker component of the
  row means (period ~121 rows at 640x480, lines across the view trimmed) relative to the mean -
  above 2 % the exposure is not a
  multiple of 8.33 ms (bands cost up to 0.02 precision, docs/VERSIONS.md "실물 노출 시간")
"""
import argparse
import math
import time

import numpy as np


def banding(gray, period_rows=121.0):
    """Amplitude of the row-mean component at the flicker period, relative to the mean.

    A sine fitted to the row means with outlier rows trimmed: a line across the view (a horizontal
    band of 6-20 dark rows) is not a flicker band (a plain Fourier amplitude read it as 2-6 %)."""
    rows = gray.astype(np.float64).mean(axis=1)
    n = np.arange(len(rows))
    floor = 0.005 * max(1.0, float(rows.mean()))          # residual noise allowed before trimming a row
    best = 0.0
    for p in np.linspace(0.85 * period_rows, 1.15 * period_rows, 13):      # readout time is approximate
        X = np.column_stack((np.ones(len(n)), np.cos(2 * np.pi * n / p), np.sin(2 * np.pi * n / p)))
        keep = np.ones(len(n), bool)
        for _ in range(4):
            coef = np.linalg.lstsq(X[keep], rows[keep], rcond=None)[0]
            res = np.abs(rows - X @ coef)
            keep = res <= max(floor, 3.0 * 1.4826 * float(np.median(res[keep])))
        best = max(best, float(np.hypot(coef[1], coef[2])))
    return best / max(1.0, float(gray.mean()))


def imu_summary(samples):
    """samples: (t, pitch rad, yaw rad, a_x) -> dict (first 20 % dropped: settling)."""
    s = np.asarray(samples, float)
    s = s[len(s) // 5:]
    t, pitch, yaw, ax = s[:, 0], s[:, 1], np.unwrap(s[:, 2]), s[:, 3]
    span = max(1e-6, t[-1] - t[0])
    return {'pitch_mean_deg': math.degrees(pitch.mean()), 'pitch_std_deg': math.degrees(pitch.std()),
            'acc_residual': float((ax - 9.81 * np.sin(pitch)).mean()),
            'yaw_drift_deg_min': math.degrees(yaw[-1] - yaw[0]) / span * 60.0, 'n': len(s)}


def verdicts(r):
    out = []
    ok = lambda c: 'OK  ' if c else 'FAIL'  # noqa: E731
    out.append(f"{ok(25 <= r['cam_hz'] <= 35)} camera {r['cam_hz']:.1f} Hz (25-35)")
    out.append(f"{'INFO'} imu {r['imu_hz']:.1f} Hz (write it in REAL_ROBOT_TEST.md 1.1)")
    out.append(f"{ok(r['odom_hz'] >= 20)} odom {r['odom_hz']:.1f} Hz (>= 20)")
    i = r['imu']
    # the node measures the rest pitch from its start (start_delay 2 s) to the start (20 s), first 20 % dropped
    node_n = int(0.8 * 18.0 * r['imu_hz'])
    out.append(f"{ok(node_n >= 200)} rest pitch samples the node will keep: {node_n} (>= 200; 0.8 x 18 s x imu Hz)")
    out.append(f"INFO rest pitch {i['pitch_mean_deg']:.3f} deg (default 0.33; rest_pitch_auto takes it)")
    out.append(f"INFO pitch std {i['pitch_std_deg']:.3f} deg standing still (keep camera_pitch_source lowpass; "
               "hybrid only after the straight-drive bag, REAL_ROBOT_TEST.md 2.2)")
    out.append(f"{ok(abs(i['acc_residual']) < 0.2)} accelerometer residual {i['acc_residual']:+.3f} m/s2 (|.| < 0.2)")
    out.append(f"INFO yaw drift {i['yaw_drift_deg_min']:+.2f} deg/min standing still")
    out.append(f"{ok(80 <= r['grey'] <= 180)} mean grey {r['grey']:.0f} (80-180)")
    out.append(f"{ok(r['band'] < 0.02)} banding {100 * r['band']:.1f} % (< 2 %: exposure a multiple of 8.33 ms)")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=20.0)
    a = ap.parse_args()
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, Imu
    rclpy.init()
    node = rclpy.create_node('day1_check')
    cam, odom, imu, bands, greys = [], [], [], [], []

    def on_img(m):
        cam.append(time.monotonic())
        if len(cam) % 10 == 0:
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
            g = img.mean(axis=2)
            bands.append(banding(g, 121.0 * m.height / 480.0))
            greys.append(float(g.mean()))

    def on_imu(m):
        q = m.orientation
        pitch = -math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        imu.append((time.monotonic(), pitch, yaw, m.linear_acceleration.x))

    node.create_subscription(Image, '/camera/image_raw', on_img, qos_profile_sensor_data)
    node.create_subscription(Imu, '/imu', on_imu, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', lambda m: odom.append(time.monotonic()), qos_profile_sensor_data)
    end = time.monotonic() + a.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    rate = lambda ts: (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 else 0.0  # noqa: E731
    if len(imu) < 10 or not cam:
        print(f'too little data: camera {len(cam)} frames, imu {len(imu)} samples (topics up? same ROS_DOMAIN_ID?)')
        return
    r = {'cam_hz': rate(cam), 'imu_hz': rate([s[0] for s in imu]), 'odom_hz': rate(odom), 'imu': imu_summary(imu),
         'grey': float(np.mean(greys)) if greys else 0.0, 'band': float(np.median(bands)) if bands else 0.0}
    print('\n'.join(verdicts(r)))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
