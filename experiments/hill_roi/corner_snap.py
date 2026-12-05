#!/usr/bin/env python3
"""Snapshot the map at the first corner of fwd_v4_222546 plus one camera frame for the figures."""
import argparse
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
os.environ.setdefault('LF_CAMERA_CALIB', str(ROOT / 'src/line_follower/config/calib_real_1204.yaml'))
os.environ.setdefault('LF_X_NEAR', '0.350')
sys.path.insert(0, str(ROOT / 'experiments' / 'hill_delete_v4'))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402

import replay_hill_delete as R  # noqa: E402

BAG = 'fwd_v4_20261204T222546'
ROOT_DIR = 'experiments/hill_roi/in_bags_v4/4_v4_autonomous'
WINDOW = [(94.2, 195.2)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--corner-t', type=float, default=121.19)
    ap.add_argument('--frame-t', type=float, default=150.0)
    ap.add_argument('--preset', nargs='*', default=[])
    a = ap.parse_args()
    node = R.OfflineNode(R.load_params({}, a.preset))
    with AnyReader([ROOT / ROOT_DIR / BAG]) as r:
        conns = {c.topic: c for c in r.connections}
        cam = conns['/camera/image_raw']
        t0 = r.start_time
        t_end = min(t0 + int((WINDOW[-1][1] + 1.0) * 1e9), r.end_time)
        odom = [(t, r.deserialize(raw, conns['/odom'].msgtype))
                for _, t, raw in r.messages(connections=[conns['/odom']], start=t0, stop=t_end)]
        imu = [(t, r.deserialize(raw, conns['/imu'].msgtype))
               for _, t, raw in r.messages(connections=[conns['/imu']], start=t0, stop=t_end)]
        od_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in odom])
        im_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in imu])
        oi = ii = 0
        grid = pose = bgr = None
        pitch = 0.0
        for _, t, raw in r.messages(connections=[cam], start=t0, stop=t_end):
            t_rel = (t - t0) * 1e-9
            if not R.in_use(t_rel, WINDOW):
                continue
            msg = r.deserialize(raw, cam.msgtype)
            ct = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            while oi < len(odom) and od_t[oi] <= ct:
                node.on_odom(odom[oi][1])
                oi += 1
            while ii < len(imu) and im_t[ii] <= ct:
                node.on_imu(imu[ii][1])
                ii += 1
            if not node.stage.process(msg):
                continue
            rel = ct - t0 * 1e-9
            if grid is None and rel >= a.corner_t:
                grid = np.ascontiguousarray(node.map.grid).copy()
                pose = node.pose
            if bgr is None and rel >= a.frame_t:
                img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
                pitch = node.pitch_at(ct)
            if grid is not None and bgr is not None:
                break
    np.savez_compressed(a.out, grid=grid, pose=np.array(pose), bgr=bgr, pitch=pitch)
    print(a.label, 'corner', a.corner_t, 'pose', np.round(pose, 3), 'frame', bgr.shape, 'pitch', round(pitch, 4))


if __name__ == '__main__':
    main()
