#!/usr/bin/env python3
"""Verify the rewritten control-share bags against their read-only originals.

For every bag and every kept topic this checks:
  * the output opens with rosbags Reader,
  * the message count matches the source,
  * the first and last message timestamps match,
  * the cumulative sha256 of the serialized payload bytes matches,
  * /gcs/recording_status is marked as rewritten and all fields other than
    bag_path are equal.

The source tree is only read.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

from mcap.reader import make_reader
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

EXCLUDED_TOPICS = {
    '/camera/image_raw',
    '/lf/perception/frame',
    '/lf/map',
    '/lf/map/patch',
}
RECORDING_STATUS_TOPIC = '/gcs/recording_status'
RECORDING_STATUS_TYPE = 'line_follower_interfaces/msg/RecordingStatus'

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


def typestore_from_mcap(bag_dir: Path):
    ts = get_typestore(Stores.ROS2_JAZZY)
    for mcap in sorted(bag_dir.glob('*.mcap')):
        with mcap.open('rb') as fh:
            summary = make_reader(fh).get_summary()
        if summary is None:
            continue
        for schema in summary.schemas.values():
            if schema.name.startswith('line_follower_interfaces/'):
                ts.register(get_types_from_msg(
                    schema.data.decode('utf-8'), schema.name))
    return ts


def collect(bag_dir: Path, keep_recording_status_raw: bool = False):
    """Return (topics, recording_status_raws, message_total)."""
    with Reader(bag_dir) as reader:
        conns = [c for c in reader.connections if c.topic not in EXCLUDED_TOPICS]
        stats = {}
        for c in conns:
            stats.setdefault(c.topic, {
                'type': c.msgtype,
                'count': 0,
                'first': None,
                'last': None,
                'sha': hashlib.sha256(),
            })
        raws = []
        total = 0
        for conn, timestamp, raw in reader.messages(connections=conns):
            st = stats[conn.topic]
            st['count'] += 1
            st['sha'].update(raw)
            if st['first'] is None or timestamp < st['first']:
                st['first'] = timestamp
            if st['last'] is None or timestamp > st['last']:
                st['last'] = timestamp
            total += 1
            if keep_recording_status_raw and conn.topic == RECORDING_STATUS_TOPIC:
                raws.append(raw)
        for st in stats.values():
            st['sha'] = st['sha'].hexdigest()
    return stats, raws, total


def compare_recording_status(src_raws, out_raws, bag_name: str, ts):
    """Check every field except bag_path.  Returns (ok, checked, old_paths)."""
    if len(src_raws) != len(out_raws):
        return False, min(len(src_raws), len(out_raws)), 0
    checked = 0
    old_paths = 0
    for a_raw, b_raw in zip(src_raws, out_raws):
        a = ts.deserialize_cdr(a_raw, RECORDING_STATUS_TYPE)
        b = ts.deserialize_cdr(b_raw, RECORDING_STATUS_TYPE)
        if b.bag_path != bag_name:
            return False, checked, old_paths
        if a.bag_path != b.bag_path:
            old_paths += 1
        a.bag_path = ''
        b.bag_path = ''
        if ts.serialize_cdr(a, RECORDING_STATUS_TYPE) != ts.serialize_cdr(
                b, RECORDING_STATUS_TYPE):
            return False, checked, old_paths
        checked += 1
    return True, checked, old_paths


def verify_one(src_bag: Path, out_bag: Path):
    ts = typestore_from_mcap(out_bag)
    src, src_rs, src_total = collect(src_bag, keep_recording_status_raw=True)
    out, out_rs, out_total = collect(out_bag, keep_recording_status_raw=True)

    topics_ok = 0
    topics_total = len(src)
    count_ok = True
    time_ok = True
    hash_ok = True
    status_note = '—'
    missing = sorted(set(src) - set(out))
    extra = sorted(set(out) - set(src))
    if missing or extra:
        hash_ok = False
        status_note = f'토픽 차이(빠짐 {len(missing)}, 추가 {len(extra)})'

    for topic, s in sorted(src.items()):
        o = out.get(topic)
        if o is None:
            continue
        if s['count'] != o['count']:
            count_ok = False
        if s['first'] != o['first'] or s['last'] != o['last']:
            time_ok = False
        if topic == RECORDING_STATUS_TOPIC:
            ok, checked, old_paths = compare_recording_status(
                src_rs, out_rs, out_bag.name, ts)
            if ok and checked == len(src_rs):
                status_note = f'고침 {checked}개'
            else:
                hash_ok = False
                status_note = f'고침 검증 실패({checked}/{len(src_rs)})'
        elif s['sha'] != o['sha']:
            hash_ok = False
            status_note = f'{topic} 바이트 다름'
        else:
            topics_ok += 1
    if RECORDING_STATUS_TOPIC in src and status_note.startswith('고침 '):
        topics_ok += 1
    if status_note == '—' and hash_ok:
        status_note = '같음'

    out_mcap = sum(p.stat().st_size for p in out_bag.glob('*.mcap'))
    return {
        'open_ok': True,
        'topics': f'{topics_ok}/{topics_total}',
        'count_ok': count_ok,
        'time_ok': time_ok,
        'hash_ok': hash_ok,
        'status_note': status_note,
        'out_mcap_bytes': out_mcap,
        'src_total': src_total,
        'out_total': out_total,
        'missing': missing,
        'extra': extra,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--source-root',
                    default='experiments/real_bags_share/in/bags_ext')
    ap.add_argument('--out-root', default='data/real_bags_20261204')
    ap.add_argument('--json-out',
                    default='experiments/real_bags_share/tmp/verify_share.json')
    args = ap.parse_args()

    src_root = Path(args.source_root)
    out_root = Path(args.out_root)

    rows = []
    for category, bags in TARGETS.items():
        for bag in bags:
            src_bag = src_root / category / bag
            out_bag = out_root / category / bag
            try:
                r = verify_one(src_bag, out_bag)
            except Exception as exc:  # noqa: BLE001 - report, do not hide
                r = {
                    'open_ok': False,
                    'topics': '0/0',
                    'count_ok': False,
                    'time_ok': False,
                    'hash_ok': False,
                    'status_note': f'오류: {type(exc).__name__}: {exc}',
                    'out_mcap_bytes': 0,
                    'src_total': 0,
                    'out_total': 0,
                    'missing': [],
                    'extra': [],
                    'error': str(exc),
                }
            r.update({'category': category, 'bag': bag})
            rows.append(r)

    print('| 분류 | bag | rosbags 열림 | 남긴 토픽 | 메시지 수 | 첫/끝 시각 | 바이트 sha256 | 출력 MB |')
    print('|---|---|---|---|---|---|---|---:|')
    for r in rows:
        def mark(ok):
            return '같음' if ok else '**다름**'
        print(
            f"| {r['category']} | `{r['bag']}` | "
            f"{'예' if r['open_ok'] else '**아니오**'} | {r['topics']} | "
            f"{mark(r['count_ok'])} | {mark(r['time_ok'])} | "
            f"{r['status_note']} | {r['out_mcap_bytes']/1e6:.3f} |"
        )

    total = sum(r['out_mcap_bytes'] for r in rows)
    max_one = max(r['out_mcap_bytes'] for r in rows)
    count_ok_bags = sum(1 for r in rows if r['count_ok'])
    all_ok = all(
        r['open_ok'] and r['count_ok'] and r['time_ok'] and r['hash_ok']
        for r in rows)

    print()
    print('| 합계 항목 | 값 |')
    print('|---|---:|')
    print(f'| bag 수 | {len(rows)} |')
    print(f'| 출력 MCAP 합계 | {total/1e6:.3f} MB |')
    print(f'| 출력 MCAP 최대 파일 | {max_one/1e6:.3f} MB |')
    print(f'| 메시지 수 일치 | {count_ok_bags}/{len(rows)} bag |')
    print(f'| 파일 하나 50 MB 이하 | {"통과" if max_one <= 50e6 else "초과"} |')
    print(f'| 합계 300 MB 이하 | {"통과" if total <= 300e6 else "초과"} |')
    print(f'| 전체 검증 | {"통과" if all_ok else "실패"} |')

    out = Path(args.json_out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({
        'rows': rows,
        'total_mcap_bytes': total,
        'max_mcap_bytes': max_one,
        'count_ok_bags': count_ok_bags,
        'all_ok': all_ok,
    }, indent=1, ensure_ascii=False) + '\n')
    print(f'\nwrote {out}')
    return 0 if all_ok else 1


if __name__ == '__main__':
    sys.exit(main())
