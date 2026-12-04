#!/usr/bin/env python3
"""Same-frame mask comparison of preset A variants on the real bags.

Feeds the same camera / odom / imu messages to several offline nodes and compares every
frame's final line mask with the reference condition (A without ROI crop):
  * a_noroi: real_board_a.yaml + rule.roi_crop False   (reference)
  * a:       real_board_a.yaml (ROI crop on)
  * lite:    real_board_a.yaml + real_board_a_lite.yaml (board area every 3rd frame)

Reports per bag: frames, frames with an identical mask, line-cell IoU (sum over frames),
fragments per frame (components >= 16 cells) and the mean |fragment difference| per frame.

    PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/compare_masks.py \
      --out experiments/real_board_trial/out/compare_masks.json
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import cv2
from rosbags.highlevel import AnyReader

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import replay_bags as RB  # noqa: E402

CFG = RB.ROOT / 'src/line_follower/config'
CONDS = {
    'a_noroi': ([CFG / 'real_board_a.yaml'], {'rule.roi_crop': False}),
    'a': ([CFG / 'real_board_a.yaml'], {}),
    'lite': ([CFG / 'real_board_a.yaml', CFG / 'real_board_a_lite.yaml'], {}),
}
REF = 'a_noroi'


def make_node(presets, overrides):
    RB.PRESETS[:] = [str(p) for p in presets]
    return RB.OfflineNode(RB.load_params(overrides))


def frags(m):
    _, _, st, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8), connectivity=8)
    return int((st[1:, cv2.CC_STAT_AREA] >= 16).sum())


def run_bag(bag_dir, windows, every):
    nodes = {k: make_node(*v) for k, v in CONDS.items()}
    acc = {k: dict(frames=0, same=0, inter=0, union=0, frags=[], dfrag=[]) for k in CONDS}
    with AnyReader([Path(bag_dir)]) as r:
        conns = {c.topic: c for c in r.connections}
        cam = conns['/camera/image_raw']
        t0 = r.start_time
        odom = [r.deserialize(raw, conns['/odom'].msgtype)
                for _, _, raw in r.messages(connections=[conns['/odom']])]
        imu = [r.deserialize(raw, conns['/imu'].msgtype)
               for _, _, raw in r.messages(connections=[conns['/imu']])]
        od_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in odom])
        im_t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in imu])
        oi = ii = k = 0
        for _, t, raw in r.messages(connections=[cam]):
            keep = (k % every == 0) and RB.in_use((t - t0) * 1e-9, windows)
            k += 1
            if not keep:
                continue
            msg = r.deserialize(raw, cam.msgtype)
            ct = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            o1 = oi
            while o1 < len(odom) and od_t[o1] <= ct:
                o1 += 1
            i1 = ii
            while i1 < len(imu) and im_t[i1] <= ct:
                i1 += 1
            masks = {}
            for name, node in nodes.items():
                for m in odom[oi:o1]:
                    node.on_odom(m)
                for m in imu[ii:i1]:
                    node.on_imu(m)
                if node.stage.process(msg):
                    obs = node.last_observation
                    masks[name] = (obs.line > 0) & (obs.valid > 0)
            oi, ii = o1, i1
            if REF not in masks:
                continue
            ref = masks[REF]
            fr = frags(ref)
            for name, m in masks.items():
                a = acc[name]
                a['frames'] += 1
                a['same'] += int(np.array_equal(m, ref))
                a['inter'] += int((m & ref).sum())
                a['union'] += int((m | ref).sum())
                f = frags(m)
                a['frags'].append(f)
                a['dfrag'].append(abs(f - fr))
    out = {}
    for name, a in acc.items():
        out[name] = dict(frames=a['frames'], same_frames=a['same'],
                         same_frac=round(a['same'] / max(a['frames'], 1), 4),
                         iou=round(a['inter'] / max(a['union'], 1), 4),
                         frags_mean=round(float(np.mean(a['frags'])), 3) if a['frags'] else None,
                         dfrag_mean=round(float(np.mean(a['dfrag'])), 3) if a['dfrag'] else None,
                         dfrag_max=int(max(a['dfrag'])) if a['dfrag'] else None)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--every', type=int, default=3)
    ap.add_argument('--bags', nargs='*', default=RB.BAGS)
    a = ap.parse_args()
    import yaml
    seg = yaml.safe_load(open(HERE / 'in/segments.yaml', encoding='utf-8'))
    res = {}
    for b in a.bags:
        win = seg['bags'][b]['use']
        res[b] = run_bag(HERE / 'in/bags' / b, win, a.every)
        print(b, json.dumps(res[b]), flush=True)
    Path(a.out).write_text(json.dumps(res, indent=1))


if __name__ == '__main__':
    main()
