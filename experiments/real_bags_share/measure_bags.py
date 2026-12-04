#!/usr/bin/env python3
"""Measure per-topic message counts and raw CDR bytes for the 2026-12-04 real bags.

Read-only on the bag directory. Output goes to a JSON file (default under
experiments/real_bags_share/tmp/, which is git-ignored).

The per-topic byte number is the sum of the serialized message payload lengths
(rosbags Reader rawdata), not compressed on-disk bytes.
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
import time
from collections import defaultdict
from pathlib import Path

import yaml
from mcap.stream_reader import StreamReader
from rosbags.rosbag2 import Reader
from rosbags.rosbag2.errors import ReaderError

VIDEO_TYPES = {
    'sensor_msgs/msg/Image',
    'sensor_msgs/msg/CompressedImage',
}
VIDEO_TOPICS = {'/camera/image_raw', '/camera/image_rect', '/camera/image_compressed'}
BIG_TOPICS = {
    '/lf/perception/frame',
    '/lf/map',
    '/lf/map/patch',
    '/lf/local_path',
}


def mcap_compression(path: Path) -> str:
    """Read the first MCAP Chunk record and return its compression id."""
    with path.open('rb') as f:
        header = f.read(8)
        if header != b'\x89MCAP0\r\n':
            return 'unknown'
        while True:
            prefix = f.read(9)
            if len(prefix) < 9:
                return 'none'
            op = prefix[0]
            length = struct.unpack_from('<Q', prefix, 1)[0]
            body = f.read(length)
            if len(body) < length:
                return 'none'
            if op == 0x06:  # Chunk
                if length < 32:
                    return 'unknown'
                slen = struct.unpack_from('<I', body, 28)[0]
                return body[32:32 + slen].decode('utf-8', 'replace') or 'none'
            if op == 0x0F:  # DataEnd
                return 'none'


def classify(topic: str, msgtype: str) -> str:
    if topic in VIDEO_TOPICS or msgtype in VIDEO_TYPES:
        return 'video'
    if topic in BIG_TOPICS:
        return 'big_array'
    return 'small'


def sidecar_files(bag_dir: Path) -> list[dict]:
    parent = bag_dir.parent
    name = bag_dir.name
    out = []
    for p in sorted(parent.glob(name + '.*')):
        if p.is_file():
            out.append({'name': p.name[len(name) + 1:], 'bytes': p.stat().st_size})
    return out


def measure_bag(bag_dir: Path) -> dict:
    meta_path = bag_dir / 'metadata.yaml'
    meta = yaml.safe_load(meta_path.read_text())['rosbag2_bagfile_information']
    declared = {}
    for entry in meta.get('topics_with_message_count', []):
        tm = entry['topic_metadata']
        declared[tm['name']] = {
            'type': tm['type'],
            'declared_count': entry['message_count'],
        }

    mcap_files = sorted(bag_dir.glob('*.mcap'))
    mcap_bytes = sum(p.stat().st_size for p in mcap_files)
    compressions = sorted({mcap_compression(p) for p in mcap_files})

    acc = defaultdict(lambda: {'count': 0, 'raw_bytes': 0})
    t0 = time.time()
    tolerant = False
    try:
        with Reader(bag_dir) as reader:
            for conn, _timestamp, raw in reader.messages():
                a = acc[conn.topic]
                a['count'] += 1
                a['raw_bytes'] += len(raw)
    except ReaderError as exc:
        # e.g. an interrupted recording without the MCAP end magic (known:
        # fwd_20261204T204355).  Read records sequentially instead.
        tolerant = True
        acc.clear()
        channel_topic = {}
        from mcap.stream_reader import Channel, Message
        for mcap_file in mcap_files:
            try:
                with mcap_file.open('rb') as fh:
                    for rec in StreamReader(fh).records:
                        if isinstance(rec, Channel):
                            channel_topic[rec.id] = rec.topic
                        elif isinstance(rec, Message):
                            topic = channel_topic.get(rec.channel_id)
                            if topic is None:
                                continue
                            a = acc[topic]
                            a['count'] += 1
                            a['raw_bytes'] += len(rec.data)
            except Exception:
                # Truncated final record: keep what was read so far.
                break
        print(f'  tolerant mcap read for {bag_dir.name}: {exc}', file=sys.stderr)
    elapsed = time.time() - t0

    topics = []
    for topic, info in sorted(declared.items()):
        got = acc.get(topic, {'count': 0, 'raw_bytes': 0})
        topics.append({
            'topic': topic,
            'type': info['type'],
            'group': classify(topic, info['type']),
            'declared_count': info['declared_count'],
            'count': got['count'],
            'raw_bytes': got['raw_bytes'],
        })
    # Topics seen in the file but missing from metadata (should not happen).
    for topic, got in acc.items():
        if topic not in declared:
            topics.append({
                'topic': topic,
                'type': '',
                'group': classify(topic, ''),
                'declared_count': 0,
                'count': got['count'],
                'raw_bytes': got['raw_bytes'],
            })

    groups = defaultdict(lambda: {'count': 0, 'raw_bytes': 0})
    for t in topics:
        g = groups[t['group']]
        g['count'] += t['count']
        g['raw_bytes'] += t['raw_bytes']

    return {
        'bag': bag_dir.name,
        'category': bag_dir.parent.name,
        'bag_dir': str(bag_dir),
        'duration_ns': meta.get('duration', {}).get('nanoseconds', 0),
        'declared_message_count': meta.get('message_count', 0),
        'mcap_files': [p.name for p in mcap_files],
        'mcap_bytes': mcap_bytes,
        'mcap_compressions': compressions,
        'tolerant_read': tolerant,
        'sidecar_files': sidecar_files(bag_dir),
        'sidecar_bytes': sum(f['bytes'] for f in sidecar_files(bag_dir)),
        'topics': topics,
        'groups': dict(groups),
        'measured_count': sum(t['count'] for t in topics),
        'measured_raw_bytes': sum(t['raw_bytes'] for t in topics),
        'read_seconds': round(elapsed, 3),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--bags-root', default='experiments/real_bags_share/in/bags_ext')
    ap.add_argument('--out', default='experiments/real_bags_share/tmp/bag_measurements.json')
    ap.add_argument('--only', nargs='*', help='bag directory names to measure')
    args = ap.parse_args()

    root = Path(args.bags_root)
    bag_dirs = sorted(p.parent for p in root.rglob('metadata.yaml'))
    if args.only:
        bag_dirs = [p for p in bag_dirs if p.name in set(args.only)]

    results = []
    for i, bag_dir in enumerate(bag_dirs, 1):
        r = measure_bag(bag_dir)
        results.append(r)
        print(
            f'[{i}/{len(bag_dirs)}] {r["category"]}/{r["bag"]} '
            f'mcap={r["mcap_bytes"]/1e9:.3f} GB raw={r["measured_raw_bytes"]/1e9:.3f} GB '
            f'video={r["groups"].get("video", {}).get("raw_bytes", 0)/1e9:.3f} GB '
            f'{r["read_seconds"]:.1f}s',
            flush=True,
        )

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({
        'bags_root': str(root),
        'bag_count': len(results),
        'bags': results,
    }, indent=1) + '\n')
    print(f'wrote {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
