#!/usr/bin/env python3
"""Field-level check of the large array topics in the real bags.

Confirms whether /lf/perception/frame, /lf/map and /lf/map/patch carry camera
image bytes or only BEV masks / line-map layers.  Read-only.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

TARGETS = ('/lf/perception/frame', '/lf/map', '/lf/map/patch', '/lf/path')


def build_typestore():
    ts = get_typestore(Stores.ROS2_JAZZY)
    custom = {}
    for f in Path('src/line_follower_interfaces/msg').glob('*.msg'):
        custom.update(get_types_from_msg(f.read_text(), f'line_follower_interfaces/msg/{f.stem}'))
    ts.register(custom)
    return ts


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--samples', type=int, default=200)
    args = ap.parse_args()
    ts = build_typestore()
    for bag in args.bags:
        print(f'===== {bag}')
        stats = {}
        with Reader(Path(bag)) as reader:
            conns = {c.id: c for c in reader.connections}
            n = 0
            for conn, _t, raw in reader.messages():
                if conn.topic not in TARGETS:
                    continue
                n += 1
                if n > args.samples:
                    continue
                m = ts.deserialize_cdr(raw, conn.msgtype)
                st = stats.setdefault(conn.topic, {'count': 0, 'max_raw': 0, 'fields': {}})
                st['count'] += 1
                st['max_raw'] = max(st['max_raw'], len(raw))
                for k in m.__dataclass_fields__:
                    v = getattr(m, k)
                    if hasattr(v, '__len__') and not isinstance(v, str) and not hasattr(v, '__dataclass_fields__'):
                        try:
                            ln = len(v)
                        except TypeError:
                            continue
                        f = st['fields'].setdefault(k, {'type': type(v).__name__, 'min_len': ln, 'max_len': ln})
                        f['min_len'] = min(f['min_len'], ln)
                        f['max_len'] = max(f['max_len'], ln)
                    elif isinstance(v, (int, float, str, bool)):
                        st['fields'].setdefault(k, {'scalar_examples': []})
                        if len(st['fields'][k]['scalar_examples']) < 3:
                            st['fields'][k]['scalar_examples'].append(v)
        for topic, st in stats.items():
            print(f'  {topic}: sampled={st["count"]} max_raw={st["max_raw"]}')
            for k, f in st['fields'].items():
                print(f'    {k}: {f}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
