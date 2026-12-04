#!/usr/bin/env python3
"""Rewrite the 2026-12-04 real bags for the control team.

Input bags are read-only.  For each of the 14 selected bags we copy every
topic except the four large ones below, byte for byte (same CDR payload, same
log/publish timestamps, same schema and channel metadata), into a new MCAP
with zstd chunk compression, and write a matching rosbag2 ``metadata.yaml``.

Only /gcs/recording_status is re-serialized: its ``bag_path`` field is replaced
with the bag name.  All other message bytes on that topic outside the string
field are preserved by patching the CDR string in place.

Sidecar files (.sys.csv, .tegrastats.log, .notes.txt, .recorder.log and the
old-code run_metadata.json) are copied to sidecars/ after removing host names
and absolute paths.
"""
from __future__ import annotations

import argparse
import json
import re
import shutil
import struct
import sys
import time
from pathlib import Path

import yaml
from mcap.records import Channel, Header, Message, Schema
from mcap.stream_reader import StreamReader
from mcap.writer import CompressionType, Writer
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

# Topic => excluded.  Everything else in the source MCAP is kept.
EXCLUDED_TOPICS = {
    '/camera/image_raw',
    '/lf/perception/frame',
    '/lf/map',
    '/lf/map/patch',
}

RECORDING_STATUS_TOPIC = '/gcs/recording_status'
RECORDING_STATUS_TYPE = 'line_follower_interfaces/msg/RecordingStatus'

# Category => bag names.  This is the owner's decision for the control share.
TARGETS = {
    '0_old_code': [
        '20261204T091104_b9fddc88',
        '20261204T091531_61cbb0d3',
        '20261204T102336_f3d4fa4d',
        '20261204T102634_50bb7129',
    ],
    '4_v4_autonomous': [
        'v4_20261204T221725',
        'fwd_v4_20261204T222546',
        'rev_v4_20261204T224028',
        'fwd_v4_20261204T230704',
    ],
    '5_v4_failed': [
        'fwd_v4_20261204T225745',
        'fwd_v4_20261204T225914',
        'fwd_v4_20261204T230356',
        'rev_v4_20261204T225510',
    ],
    '3_spin_test': [
        'spin_ccw_20261204T213552',
        'spin_cw_20261204T213808',
    ],
}

SIDECAR_SUFFIXES = ('.sys.csv', '.tegrastats.log', '.notes.txt', '.recorder.log')


def build_typestore(schema_records) -> object:
    ts = get_typestore(Stores.ROS2_JAZZY)
    for schema in schema_records.values():
        if schema.name.startswith('line_follower_interfaces/'):
            ts.register(get_types_from_msg(schema.data.decode('utf-8'), schema.name))
    return ts


def patch_recording_status(raw: bytes, ts, bag_name: str):
    """Return new CDR bytes with only bag_path changed, plus validation info.

    The CDR string is patched in place (length prefix and padding are rebuilt)
    so every other byte of the message, including padding, is unchanged.
    """
    msg = ts.deserialize_cdr(raw, RECORDING_STATUS_TYPE)
    old = msg.bag_path
    if old == bag_name:
        return raw, old, True

    old_b = old.encode('utf-8')
    new_b = bag_name.encode('utf-8')
    idx = raw.find(old_b)
    if idx < 4:
        raise ValueError(f'bag_path string not found in {RECORDING_STATUS_TOPIC}')
    if struct.unpack_from('<I', raw, idx - 4)[0] != len(old_b) + 1:
        raise ValueError('bag_path length prefix mismatch')
    start = idx - 4
    pad_old = (-(len(old_b) + 1)) % 4
    end = start + 4 + len(old_b) + 1 + pad_old
    if end > len(raw):
        raise ValueError('bag_path field runs past the message')
    pad_new = (-(len(new_b) + 1)) % 4
    span = (
        struct.pack('<I', len(new_b) + 1)
        + new_b
        + b'\x00'
        + b'\x00' * pad_new
    )
    new_raw = raw[:start] + span + raw[end:]

    msg2 = ts.deserialize_cdr(new_raw, RECORDING_STATUS_TYPE)
    if msg2.bag_path != bag_name:
        raise ValueError('patched bag_path did not round-trip')
    msg.bag_path = ''
    msg2.bag_path = ''
    if ts.serialize_cdr(msg, RECORDING_STATUS_TYPE) != ts.serialize_cdr(
            msg2, RECORDING_STATUS_TYPE):
        raise ValueError('fields other than bag_path changed')
    return new_raw, old, True


def rewrite_mcap(src_files, out_file: Path, bag_name: str, ts):
    """Copy kept records into one zstd MCAP.  Returns per-topic statistics."""
    out_file.parent.mkdir(parents=True, exist_ok=True)
    stats = {}
    schemas = {}
    new_schema_ids = {}
    new_channel_ids = {}
    rewritten = 0
    skipped_meta = 0

    with out_file.open('wb') as fh:
        writer = Writer(
            fh,
            chunk_size=1024 * 1024,
            compression=CompressionType.ZSTD,
            enable_crcs=True,
        )
        writer.start(profile='ros2', library='lf-share-rewrite')
        try:
            for src_file in src_files:
                with src_file.open('rb') as src:
                    for rec in StreamReader(src).records:
                        if isinstance(rec, Schema):
                            schemas.setdefault(rec.id, rec)
                        elif isinstance(rec, Channel):
                            if rec.topic in EXCLUDED_TOPICS:
                                continue
                            if rec.id not in new_channel_ids:
                                if rec.schema_id not in new_schema_ids:
                                    sc = schemas[rec.schema_id]
                                    new_schema_ids[rec.schema_id] = writer.register_schema(
                                        sc.name, sc.encoding, sc.data)
                                new_channel_ids[rec.id] = writer.register_channel(
                                    rec.topic,
                                    rec.message_encoding,
                                    new_schema_ids[rec.schema_id],
                                    metadata=dict(rec.metadata),
                                )
                        elif isinstance(rec, Message):
                            new_id = new_channel_ids.get(rec.channel_id)
                            if new_id is None:
                                continue
                            data, did_rewrite = _maybe_patch(rec, bag_name, ts)
                            if did_rewrite:
                                rewritten += 1
                            writer.add_message(
                                new_id,
                                rec.log_time,
                                data,
                                rec.publish_time,
                                rec.sequence,
                            )
                            st = stats.setdefault(new_id, {
                                'count': 0, 'first': None, 'last': None})
                            st['count'] += 1
                            if st['first'] is None or rec.log_time < st['first']:
                                st['first'] = rec.log_time
                            if st['last'] is None or rec.log_time > st['last']:
                                st['last'] = rec.log_time
                        elif isinstance(rec, Header):
                            pass
                        else:
                            # Drop MCAP Metadata records (stale topic list and
                            # counts).  rosbag2 does not need them.
                            if rec.__class__.__name__ == 'Metadata':
                                skipped_meta += 1
        finally:
            writer.finish()
    return stats, new_channel_ids, new_schema_ids, rewritten, skipped_meta


# Channel-id -> topic map is needed inside rewrite_mcap; keep a module-level
# cache filled while reading channels.
_CHANNEL_TOPIC = {}


def _maybe_patch(rec, bag_name, ts):
    topic = _CHANNEL_TOPIC.get(rec.channel_id)
    if topic != RECORDING_STATUS_TOPIC:
        return rec.data, False
    new_raw, _old, _did = patch_recording_status(rec.data, ts, bag_name)
    return new_raw, True


def write_metadata_yaml(orig_meta: dict, out_file: Path, out_name: str,
                        topics: dict) -> dict:
    """Build rosbag2 metadata.yaml in the original format, minus removed topics."""
    meta = json.loads(json.dumps(orig_meta))  # deep copy, keeps order
    kept = []
    seen = set()
    for entry in meta.get('topics_with_message_count', []):
        tm = entry['topic_metadata']
        name = tm['name']
        if name in EXCLUDED_TOPICS:
            continue
        if name not in topics:
            continue
        entry['message_count'] = topics[name]['count']
        kept.append(entry)
        seen.add(name)
    for name in sorted(topics):
        if name in seen or name in EXCLUDED_TOPICS:
            continue
        info = topics[name]
        kept.append({
            'topic_metadata': {
                'name': name,
                'type': info['type'],
                'serialization_format': 'cdr',
                'offered_qos_profiles': [],
                'type_description_hash': '',
            },
            'message_count': info['count'],
        })
    meta['topics_with_message_count'] = kept

    counted = [t for t in topics.values() if t['count'] > 0]
    if counted:
        start_ns = min(t['first'] for t in counted)
        end_ns = max(t['last'] for t in counted)
    else:
        start_ns = meta.get('starting_time', {}).get('nanoseconds_since_epoch', 0)
        end_ns = start_ns
    duration = max(0, end_ns - start_ns)
    message_count = sum(t['count'] for t in topics.values())

    meta['duration'] = {'nanoseconds': duration}
    meta['starting_time'] = {'nanoseconds_since_epoch': start_ns}
    meta['message_count'] = message_count
    meta['relative_file_paths'] = [out_name]
    meta['files'] = [{
        'path': out_name,
        'starting_time': {'nanoseconds_since_epoch': start_ns},
        'duration': {'nanoseconds': duration},
        'message_count': message_count,
    }]
    meta['custom_data'] = None
    meta['ros_distro'] = 'jazzy'
    meta['storage_identifier'] = 'mcap'
    meta['version'] = 9

    (out_file.parent / 'metadata.yaml').write_text(
        yaml.safe_dump({'rosbag2_bagfile_information': meta},
                       sort_keys=False, allow_unicode=True))
    return meta


def clean_text(text: str, bag_name: str) -> str:
    text = re.sub(r'/ws/bags/[A-Za-z0-9_.-]+', bag_name, text)
    text = re.sub(r'/home/[A-Za-z0-9._-]+/', '', text)
    text = re.sub(r'/media/[A-Za-z0-9._-]+/', '', text)
    text = text.replace('~/', '')
    return text


def clean_json(value, bag_name: str):
    if isinstance(value, dict):
        out = {}
        for k, v in value.items():
            if k == 'hostname':
                continue
            out[k] = clean_json(v, bag_name)
        return out
    if isinstance(value, list):
        return [clean_json(v, bag_name) for v in value]
    if isinstance(value, str):
        return clean_text(value, bag_name)
    return value


def copy_sidecars(src_bag_dir: Path, out_root: Path, bag_name: str) -> list[dict]:
    """Copy and sanitize sidecars for one bag.  Returns copied file info."""
    out_dir = out_root / 'sidecars'
    out_dir.mkdir(parents=True, exist_ok=True)
    copied = []
    parent = src_bag_dir.parent
    for suffix in SIDECAR_SUFFIXES:
        src = parent / (bag_name + suffix)
        if not src.is_file():
            continue
        text = src.read_text('utf-8', errors='replace')
        dst = out_dir / (bag_name + suffix)
        dst.write_text(clean_text(text, bag_name))
        copied.append({'name': dst.name, 'bytes': dst.stat().st_size})
    run_meta = src_bag_dir / 'run_metadata.json'
    if run_meta.is_file():
        data = json.loads(run_meta.read_text('utf-8'))
        data = clean_json(data, bag_name)
        dst = out_dir / (bag_name + '.run_metadata.json')
        dst.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')
        copied.append({'name': dst.name, 'bytes': dst.stat().st_size})
    return copied


def rewrite_bag(src_root: Path, out_root: Path, category: str, bag_name: str) -> dict:
    global _CHANNEL_TOPIC
    src_bag_dir = src_root / category / bag_name
    src_mcaps = sorted(src_bag_dir.glob('*.mcap'))
    if not src_mcaps:
        raise FileNotFoundError(f'no MCAP in {src_bag_dir}')
    orig_meta = yaml.safe_load(
        (src_bag_dir / 'metadata.yaml').read_text())['rosbag2_bagfile_information']

    # First pass over schemas so the typestore can decode recording_status.
    schema_records = {}
    channel_topics = {}
    channel_schema = {}
    for src in src_mcaps:
        with src.open('rb') as fh:
            for rec in StreamReader(fh).records:
                if isinstance(rec, Schema):
                    schema_records.setdefault(rec.id, rec)
                elif isinstance(rec, Channel):
                    channel_topics[rec.id] = rec.topic
                    channel_schema[rec.id] = rec.schema_id
    ts = build_typestore(schema_records)
    _CHANNEL_TOPIC = channel_topics

    out_dir = out_root / category / bag_name
    out_mcap = out_dir / f'{bag_name}.mcap'
    t0 = time.time()
    stats, new_channel_ids, new_schema_ids, rewritten, skipped_meta = rewrite_mcap(
        src_mcaps, out_mcap, bag_name, ts)

    # Map new channel id -> topic and topic -> type.
    id_to_topic = {
        new_id: channel_topics[old_id]
        for old_id, new_id in new_channel_ids.items()
    }
    topic_type = {}
    for entry in orig_meta.get('topics_with_message_count', []):
        topic_type[entry['topic_metadata']['name']] = entry['topic_metadata']['type']
    for old_cid in new_channel_ids:
        topic = channel_topics[old_cid]
        if topic not in topic_type:
            topic_type[topic] = schema_records[channel_schema[old_cid]].name

    topics = {}
    for new_cid, st in stats.items():
        topic = id_to_topic[new_cid]
        topics[topic] = {
            'count': st['count'],
            'first': st['first'],
            'last': st['last'],
            'type': topic_type.get(topic, ''),
        }
    # Make sure zero-message kept topics are still listed.
    for old_cid, new_cid in new_channel_ids.items():
        topic = channel_topics[old_cid]
        if topic not in topics:
            topics[topic] = {
                'count': 0, 'first': None, 'last': None,
                'type': topic_type.get(topic, ''),
            }

    meta = write_metadata_yaml(orig_meta, out_mcap, out_mcap.name, topics)
    sidecars = copy_sidecars(src_bag_dir, out_root, bag_name)

    mcap_bytes = out_mcap.stat().st_size
    info = {
        'category': category,
        'bag': bag_name,
        'out_mcap': str(out_mcap),
        'mcap_bytes': mcap_bytes,
        'messages': meta['message_count'],
        'topics': {k: v['count'] for k, v in sorted(topics.items())},
        'rewritten_recording_status': rewritten,
        'dropped_metadata_records': skipped_meta,
        'sidecars': sidecars,
        'seconds': round(time.time() - t0, 1),
    }
    print(
        f'[{category}/{bag_name}] {mcap_bytes/1e6:.3f} MB '
        f'{info["messages"]} msgs {len(topics)} topics '
        f'rec_status_rewritten={rewritten} {info["seconds"]}s',
        flush=True,
    )
    return info


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--source-root',
                    default='experiments/real_bags_share/in/bags_ext')
    ap.add_argument('--out-root', default='data/real_bags_20261204')
    ap.add_argument('--manifest',
                    default='experiments/real_bags_share/tmp/rewrite_manifest.json')
    args = ap.parse_args()

    src_root = Path(args.source_root)
    out_root = Path(args.out_root)
    out_root.mkdir(parents=True, exist_ok=True)

    results = []
    for category, bags in TARGETS.items():
        for bag in bags:
            results.append(rewrite_bag(src_root, out_root, category, bag))

    total = sum(r['mcap_bytes'] for r in results)
    side = sum(s['bytes'] for r in results for s in r['sidecars'])
    max_one = max(r['mcap_bytes'] for r in results)
    print(f'TOTAL mcap={total/1e6:.3f} MB sidecars={side/1e6:.3f} MB '
          f'max={max_one/1e6:.3f} MB bags={len(results)}')

    manifest = Path(args.manifest)
    manifest.parent.mkdir(parents=True, exist_ok=True)
    manifest.write_text(json.dumps({
        'source_root': str(src_root),
        'out_root': str(out_root),
        'bags': results,
    }, indent=1, ensure_ascii=False) + '\n')
    print(f'wrote {manifest}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
