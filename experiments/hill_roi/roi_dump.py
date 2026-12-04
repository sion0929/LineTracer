#!/usr/bin/env python3
"""Dump per-frame line/valid masks and the final map for the ROI-crop verification (G1/G2/G3).

One code version per process, selected by PYTHONPATH (old = tmp/main_src, new = src/line_follower):
    PYTHONPATH=experiments/hill_roi/tmp/main_src/src/line_follower python roi_dump.py --label old ...
    PYTHONPATH=src/line_follower                               python roi_dump.py --label new ...

Frames are sampled every `--every` (default 2). line/valid are packed (np.packbits) and all frames
of one bag are stored in one .npz together with the final map grid and per-frame view/time.
"""
import argparse
import hashlib
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
os.environ.setdefault('LF_CAMERA_CALIB', str(ROOT / 'src/line_follower/config/calib_real_1204.yaml'))
os.environ.setdefault('LF_X_NEAR', '0.350')
sys.path.insert(0, str(ROOT / 'experiments' / 'hill_delete_v4'))

import numpy as np  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402

import replay_hill_delete as R  # noqa: E402
from line_follower import vision  # noqa: E402

R.BAGS = {
    'v4_20261204T221725': ('experiments/hill_roi/in_bags_v4/4_v4_autonomous', [(30.2, 176.2)]),
    'fwd_v4_20261204T222546': ('experiments/hill_roi/in_bags_v4/4_v4_autonomous', [(94.2, 195.2)]),
    'rev_v4_20261204T224028': ('experiments/hill_roi/in_bags_v4/4_v4_autonomous', [(94.6, 172.6)]),
    'fwd_v4_20261204T230704': ('experiments/hill_roi/in_bags_v4/4_v4_autonomous', [(5.2, 65.2)]),
    'teleop_20261204T192753': ('experiments/hill_roi/in_bags', [(0.0, 20.0)]),
}
SHORT = {k: R.SHORT[k] for k in R.BAGS}


def run(bag, every, preset):
    root, windows = R.BAGS[bag]
    params = R.load_params({}, preset)
    node = R.OfflineNode(params)
    lines, valids, ts, views, ms = [], [], [], [], []
    with AnyReader([ROOT / root / bag]) as r:
        conns = {c.topic: c for c in r.connections}
        ot = R.ODOM_TOPIC.get(bag, '/odom')
        cam = conns['/camera/image_raw']
        t0 = r.start_time
        t_end = min(t0 + int((windows[-1][1] + 1.0) * 1e9), r.end_time)
        odom = [(t, r.deserialize(raw, conns[ot].msgtype))
                for _, t, raw in r.messages(connections=[conns[ot]], start=t0, stop=t_end)]
        imu = [(t, r.deserialize(raw, conns['/imu'].msgtype))
               for _, t, raw in r.messages(connections=[conns['/imu']], start=t0, stop=t_end)]
        od_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in odom])
        im_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in imu])
        oi = ii = k = 0
        for _, t, raw in r.messages(connections=[cam], start=t0, stop=t_end):
            t_rel = (t - t0) * 1e-9
            keep = (k % every == 0) and R.in_use(t_rel, windows)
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
            tic = time.perf_counter()
            ok = node.stage.process(msg)
            ms.append((time.perf_counter() - tic) * 1e3)
            if not ok:
                continue
            obs = node.last_observation
            lines.append((obs.line > 0))
            valids.append((obs.valid > 0))
            ts.append(round(ct - t0 * 1e-9, 3))
            views.append(R.view_max(obs.valid))
    line = np.packbits(np.stack(lines), axis=2) if lines else np.zeros((0, vision.BH, 0), np.uint8)
    valid = np.packbits(np.stack(valids), axis=2) if valids else np.zeros((0, vision.BH, 0), np.uint8)
    grid = np.ascontiguousarray(node.map.grid)
    return dict(line=line, valid=valid, t=np.array(ts), view=np.array(views), ms=np.array(ms),
                grid=grid, map_sha=hashlib.sha256(grid.tobytes()).hexdigest()[:16],
                bh=vision.BH, bw=vision.BW)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--bags', nargs='*', default=list(R.BAGS))
    ap.add_argument('--every', type=int, default=2)
    ap.add_argument('--preset', nargs='*', default=[])
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for bag in a.bags:
        tic = time.perf_counter()
        d = run(bag, a.every, a.preset)
        np.savez_compressed(out / f'{a.label}_{SHORT[bag]}.npz', **d)
        print(a.label, bag, len(d['t']), f'{time.perf_counter() - tic:.1f}s',
              'ms_mean', round(float(d['ms'].mean()), 2), 'ms_p95',
              round(float(np.percentile(d['ms'], 95)), 2), 'view_min', round(float(d['view'].min()), 3),
              'map_sha', d['map_sha'], flush=True)


if __name__ == '__main__':
    main()
