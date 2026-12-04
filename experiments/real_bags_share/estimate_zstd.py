#!/usr/bin/env python3
"""Re-write a few small bags without video (and without video+big arrays) to
measure the MCAP zstd chunk compression ratio.

Outputs go under experiments/real_bags_share/tmp/ (git-ignored).  The source
bags are only read.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

from rosbags.rosbag2 import Reader, Writer
from rosbags.rosbag2.enums import CompressionFormat, CompressionMode, StoragePlugin
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

VIDEO_TYPES = {'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'}
VIDEO_TOPICS = {'/camera/image_raw', '/camera/image_rect', '/camera/image_compressed'}
BIG_TOPICS = {'/lf/perception/frame', '/lf/map', '/lf/map/patch', '/lf/local_path'}


def group_of(topic: str, msgtype: str) -> str:
    if topic in VIDEO_TOPICS or msgtype in VIDEO_TYPES:
        return 'video'
    if topic in BIG_TOPICS:
        return 'big_array'
    return 'small'


def build_typestore() -> object:
    ts = get_typestore(Stores.ROS2_JAZZY)
    custom = {}
    for f in Path('src/line_follower_interfaces/msg').glob('*.msg'):
        custom.update(get_types_from_msg(
            f.read_text(), f'line_follower_interfaces/msg/{f.stem}'))
    ts.register(custom)
    return ts


def make_writer(path: Path):
    w = Writer(path, version=9, storage_plugin=StoragePlugin.MCAP)
    w.set_compression(CompressionMode.STORAGE, CompressionFormat.ZSTD)
    w.open()
    return w


def rewrite(bag_dir: Path, out_root: Path, typestore) -> dict:
    name = bag_dir.name
    out_a = out_root / name / 'no_video'
    out_b = out_root / name / 'no_video_no_big'
    for p in (out_a, out_b):
        if p.exists():
            shutil.rmtree(p)

    wa = make_writer(out_a)
    wb = make_writer(out_b)
    keep = {'video': False, 'big_array': True, 'small': True}
    conn_a = {}
    conn_b = {}
    raw = {'no_video': 0, 'no_video_no_big': 0}
    counts = {'no_video': 0, 'no_video_no_big': 0}
    try:
        with Reader(bag_dir) as reader:
            for conn in reader.connections:
                g = group_of(conn.topic, conn.msgtype)
                if g in ('big_array', 'small'):
                    conn_a[conn.id] = wa.add_connection(
                        conn.topic, conn.msgtype, typestore=typestore,
                        offered_qos_profiles=conn.ext.offered_qos_profiles)
                if g == 'small':
                    conn_b[conn.id] = wb.add_connection(
                        conn.topic, conn.msgtype, typestore=typestore,
                        offered_qos_profiles=conn.ext.offered_qos_profiles)
            for conn, timestamp, data in reader.messages():
                g = group_of(conn.topic, conn.msgtype)
                if g in ('big_array', 'small'):
                    wa.write(conn_a[conn.id], timestamp, data)
                    raw['no_video'] += len(data)
                    counts['no_video'] += 1
                if g == 'small':
                    wb.write(conn_b[conn.id], timestamp, data)
                    raw['no_video_no_big'] += len(data)
                    counts['no_video_no_big'] += 1
    finally:
        wa.close()
        wb.close()

    def mcap_size(p: Path) -> int:
        return sum(f.stat().st_size for f in p.glob('*.mcap'))

    size_a = mcap_size(out_a)
    size_b = mcap_size(out_b)
    big_raw = raw['no_video'] - raw['no_video_no_big']
    return {
        'bag': name,
        'category': bag_dir.parent.name,
        'out_dir': str(out_root),
        'no_video': {
            'kept_raw_bytes': raw['no_video'],
            'messages': counts['no_video'],
            'mcap_bytes': size_a,
            'ratio': size_a / raw['no_video'] if raw['no_video'] else None,
        },
        'no_video_no_big': {
            'kept_raw_bytes': raw['no_video_no_big'],
            'messages': counts['no_video_no_big'],
            'mcap_bytes': size_b,
            'ratio': size_b / raw['no_video_no_big'] if raw['no_video_no_big'] else None,
        },
        'big_array_raw_bytes': big_raw,
        'big_array_implied_ratio': (
            (size_a - size_b) / big_raw if big_raw else None),
        'small_only_ratio': (
            size_b / raw['no_video_no_big'] if raw['no_video_no_big'] else None),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+', help='bag directory paths')
    ap.add_argument('--out-root', default='experiments/real_bags_share/tmp/rewrite')
    ap.add_argument('--json', default='experiments/real_bags_share/tmp/zstd_samples.json')
    args = ap.parse_args()

    typestore = build_typestore()
    results = []
    for bag in args.bags:
        r = rewrite(Path(bag), Path(args.out_root), typestore)
        results.append(r)
        print(json.dumps(r, indent=1), flush=True)

    Path(args.json).write_text(json.dumps(results, indent=1) + '\n')
    print(f'wrote {args.json}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
