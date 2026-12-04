#!/usr/bin/env python3
"""Plot /cmd_vel and /odom linear/angular speed for one shared bag.

The PNG is written without text metadata or local paths, and is kept well
under the 512 KB limit.
"""
from __future__ import annotations

import argparse
import io
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


def load(bag_dir: Path):
    ts = get_typestore(Stores.ROS2_JAZZY)
    cmd = []
    odom = []
    with Reader(bag_dir) as reader:
        conns = {c.topic: c for c in reader.connections}
        for topic in ('/cmd_vel', '/odom'):
            if topic not in conns:
                continue
            conn = conns[topic]
            rows = []
            for _c, timestamp, raw in reader.messages(connections=[conn]):
                msg = ts.deserialize_cdr(raw, conn.msgtype)
                if topic == '/cmd_vel':
                    rows.append((timestamp, msg.linear.x, msg.angular.z))
                else:
                    rows.append((timestamp,
                                 msg.twist.twist.linear.x,
                                 msg.twist.twist.angular.z))
            if topic == '/cmd_vel':
                cmd = rows
            else:
                odom = rows
    return cmd, odom


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        '--bag',
        default='data/real_bags_20261204/4_v4_autonomous/'
                'fwd_v4_20261204T222546')
    ap.add_argument(
        '--out',
        default='data/real_bags_20261204/fig_cmd_vs_odom.png')
    args = ap.parse_args()

    cmd, odom = load(Path(args.bag))
    if not cmd or not odom:
        print('missing /cmd_vel or /odom', file=sys.stderr)
        return 1
    t0 = min(cmd[0][0], odom[0][0])
    ct = [(t - t0) / 1e9 for t, _, _ in cmd]
    cl = [v for _, v, _ in cmd]
    ca = [v for _, _, v in cmd]
    ot = [(t - t0) / 1e9 for t, _, _ in odom]
    ol = [v for _, v, _ in odom]
    oa = [v for _, _, v in odom]

    fig, axes = plt.subplots(2, 1, figsize=(11, 6.4), sharex=True)
    axes[0].plot(ct, cl, label='cmd linear', lw=1.0)
    axes[0].plot(ot, ol, label='odom linear', lw=0.8, alpha=0.8)
    axes[0].set_ylabel('linear speed [m/s]')
    axes[0].legend(loc='upper right')
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(ct, ca, label='cmd angular', lw=1.0)
    axes[1].plot(ot, oa, label='odom angular', lw=0.8, alpha=0.8)
    axes[1].set_ylabel('angular speed [rad/s]')
    axes[1].set_xlabel('bag time [s]')
    axes[1].legend(loc='upper right')
    axes[1].grid(True, alpha=0.3)

    fig.suptitle('fwd_v4_20261204T222546: command vs odom')
    fig.tight_layout()
    buf = io.BytesIO()
    fig.savefig(buf, format='png', dpi=110, bbox_inches='tight')
    plt.close(fig)
    buf.seek(0)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    im = Image.open(buf)
    im.save(out, format='PNG', optimize=True)
    print(f'wrote {out} ({out.stat().st_size} bytes)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
