#!/usr/bin/env python3
"""Fit camera mount pitch from three transverse black tape strips on level ground."""
import argparse
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np


NOMINAL = np.array([0.50, 1.00, 1.30])


def capture(seconds, capture_imu):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, Imu

    frames, pitch = [], []
    next_frame = 0.0

    def image(msg):
        nonlocal next_frame
        now = time.monotonic()
        if now < next_frame:
            return
        next_frame = now + 0.20
        conversions = {'rgb8': cv2.COLOR_RGB2GRAY, 'bgr8': cv2.COLOR_BGR2GRAY}
        if msg.encoding not in (*conversions, 'mono8'):
            raise ValueError(f'unsupported image encoding {msg.encoding}')
        channels = 1 if msg.encoding == 'mono8' else 3
        pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        pixels = pixels[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
        frames.append(pixels[:, :, 0].copy() if channels == 1 else
                      cv2.cvtColor(pixels, conversions[msg.encoding]))

    def imu(msg):
        if msg.orientation_covariance[0] == -1:
            return
        q = msg.orientation
        if 0.99 <= math.sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z) <= 1.01:
            # Same nose-up convention as PoseEstimator.on_imu.
            pitch.append(-math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))))

    rclpy.init()
    node = rclpy.create_node('field_camera_pitch')
    try:
        node.create_subscription(Image, '/camera/image_raw', image, qos_profile_sensor_data)
        if capture_imu:
            node.create_subscription(Imu, '/imu', imu, qos_profile_sensor_data)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if len(frames) < 5:
        raise ValueError(f'only {len(frames)} camera frames, need at least 5')
    if capture_imu and (len(pitch) < 10 or np.std(pitch) > math.radians(0.10)):
        raise ValueError('need a stable /imu reading or --body-pitch-deg')
    return frames, float(np.median(pitch)) if capture_imu else None


def tape_distances(gray, theta, vision):
    if gray.shape != (vision.H, vision.W):
        raise ValueError('expected the raw 640x480 frame used by vision.py')
    bev, valid = vision.bev_warp(vision.undistort(gray), theta)
    # All three strips span this central window. A dark spot or off-centre line
    # should not darken its median. A local background handles uneven lighting.
    mid = vision.BW // 2
    half = round(0.10 / vision.RES)
    columns = slice(mid - half, mid + half + 1)
    profile = np.median(bev[:, columns], axis=1).astype(np.float32)
    background = cv2.morphologyEx(profile[:, None], cv2.MORPH_CLOSE,
                                 np.ones((43, 1), np.uint8))[:, 0]
    contrast = background - profile
    marked = (contrast >= 25) & (valid[:, columns] > 0).all(axis=1)
    edges = np.flatnonzero(np.diff(np.r_[False, marked, False]))
    # Use the exact row affine transform of bev_warp's destination corners.
    step = (vision.X_FAR - vision.X_NEAR) / (vision.BH - 1)
    centers = [vision.X_FAR - step * np.average(np.arange(start, end),
                                               weights=contrast[start:end])
               for start, end in zip(edges[::2], edges[1::2])
               if 0.010 <= (end - start) * step <= 0.20]
    if len(centers) != 3:
        raise ValueError(f'found {len(centers)} transverse dark bands, expected 3')
    return np.array(centers[::-1])


def fit_pitch(distances, cam_x, cam_h):
    # Subtracting a nose-up pitch correction from the observed ray angle
    # gives the ground ray. The small-angle slope is
    # (cam_h + (x - cam_x)**2 / cam_h) * pi / 180 metres per degree.
    ray = np.arctan2(cam_h, distances - cam_x)
    candidates = np.radians(np.linspace(-2.0, 2.0, 801))
    corrected = cam_x + cam_h / np.tan(ray - candidates[:, None])
    errors = corrected - NOMINAL
    index = np.argmin(np.sum(errors**2, axis=1))
    return candidates[index], corrected[index]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, help='saved raw 640x480 image instead of ROS')
    parser.add_argument('--body-pitch-deg', type=float, help='stationary IMU pitch, nose up positive')
    parser.add_argument('--seconds', type=float, default=4.0)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 2.0:
        parser.error('--seconds must be finite and >= 2')
    if args.image and args.body_pitch_deg is None:
        parser.error('--image requires --body-pitch-deg from the capture')
    if args.body_pitch_deg is not None and not math.isfinite(args.body_pitch_deg):
        parser.error('--body-pitch-deg must be finite')

    # The 1.30 m tape can fall beyond the driving BEV before correction.
    # Extend only this process's grid and use the same projection and calibration.
    os.environ['LF_X_FAR'] = '2.50'
    from line_follower import vision

    cv2.setNumThreads(1)
    try:
        if args.image:
            gray = cv2.imread(str(args.image), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                raise ValueError(f'cannot read {args.image}')
            frames, body = [gray], None
        else:
            frames, body = capture(args.seconds, args.body_pitch_deg is None)
        if args.body_pitch_deg is not None:
            body = math.radians(args.body_pitch_deg)
        theta = body + vision.MOUNT_PITCH
        measurements = []
        failure = ''
        for frame in frames:
            try:
                measurements.append(tape_distances(frame, theta, vision))
            except ValueError as exc:
                failure = str(exc)
        if len(measurements) < math.ceil(0.8 * len(frames)):
            raise ValueError(f'{len(measurements)}/{len(frames)} frames detected all tapes ({failure})')
        measured = np.median(measurements, axis=0)
        delta, corrected = fit_pitch(measured, vision.CAM_X, vision.CAM_H)
        print(f'Calibration {vision.CALIB_FILE or "built-in"}, CAM_H={vision.CAM_H:.3f} m, '
              f'body pitch={math.degrees(body):+.3f} deg, usable frames={len(measurements)}/{len(frames)}')
        for nominal, raw, fixed in zip(NOMINAL, measured, corrected):
            print(f'{nominal:.2f} m: measured {raw:.3f} m ({100 * (raw-nominal):+.1f} cm), '
                  f'corrected {fixed:.3f} m ({100 * (fixed-nominal):+.1f} cm)')
        if np.max(np.ptp(measurements, axis=0)) > 0.03:
            raise ValueError('tape distance varied by more than 3 cm across frames')
        if abs(delta) >= math.radians(2.0) or np.max(np.abs(corrected - NOMINAL)) > 0.03:
            raise ValueError('pitch fit at ±2 deg limit or residual exceeds 3 cm')
        print(f'Pitch correction {math.degrees(delta):+.3f} deg')
        print(f'pitch: {vision.MOUNT_PITCH + delta:.7f}  # YAML value, radians, nose up positive')
    except (ValueError, cv2.error) as exc:
        parser.exit(1, f'FAIL: {exc}\n')


if __name__ == '__main__':
    main()
