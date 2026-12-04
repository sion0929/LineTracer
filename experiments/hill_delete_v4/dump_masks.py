#!/usr/bin/env python3
"""Dump line masks for a few frames, to measure how different the before/after masks are.

Run once per code version (PYTHONPATH selects it), then compare the two .npz files:
    PYTHONPATH=.../main_src/src/line_follower python dump_masks.py --bag 20261204T091531_61cbb0d3 ...
    PYTHONPATH=src/line_follower                 python dump_masks.py --bag 20261204T091531_61cbb0d3 ...
"""
import argparse
import json
import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
os.environ.setdefault('LF_CAMERA_CALIB', str(ROOT / 'src/line_follower/config/calib_real_1204.yaml'))
os.environ.setdefault('LF_X_NEAR', '0.350')

import numpy as np  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402

import replay_hill_delete as R  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--preset', nargs='*', default=[])
    ap.add_argument('--pitch', default='default')
    ap.add_argument('--every', type=int, default=2)
    ap.add_argument('--save-every', type=int, default=5)
    a = ap.parse_args()
    root, windows = R.BAGS[a.bag]
    params = R.load_params({}, a.preset, None if a.pitch == 'default' else a.pitch)
    node = R.OfflineNode(params)
    lines, valids, times = [], [], []
    with AnyReader([ROOT / root / a.bag]) as r:
        conns = {c.topic: c for c in r.connections}
        ot = R.ODOM_TOPIC.get(a.bag, '/odom')
        cam = conns['/camera/image_raw']
        t0 = r.start_time
        t_end = min(t0 + int((windows[-1][1] + 1.0) * 1e9), r.end_time)
        odom = [(t, r.deserialize(raw, conns[ot].msgtype))
                for _, t, raw in r.messages(connections=[conns[ot]], start=t0, stop=t_end)]
        imu = [(t, r.deserialize(raw, conns['/imu'].msgtype))
               for _, t, raw in r.messages(connections=[conns['/imu']], start=t0, stop=t_end)]
        od_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in odom])
        im_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in imu])
        oi = ii = k = saved = 0
        for _, t, raw in r.messages(connections=[cam], start=t0, stop=t_end):
            t_rel = (t - t0) * 1e-9
            keep = (k % a.every == 0) and R.in_use(t_rel, windows)
            k += 1
            if not keep:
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
            if saved % a.save_every == 0:
                obs = node.last_observation
                lines.append((obs.line > 0).astype(np.uint8))
                valids.append((obs.valid > 0).astype(np.uint8))
                times.append(round(ct - t0 * 1e-9, 3))
            saved += 1
    np.savez_compressed(a.out, t=np.array(times), line=np.stack(lines), valid=np.stack(valids))
    print(a.bag, a.pitch, 'saved', len(times), '->', a.out)


if __name__ == '__main__':
    main()
