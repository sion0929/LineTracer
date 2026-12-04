#!/usr/bin/env python3
"""Check that the src options (rule.thin_open 3 + rule.comp_filter + rule.board_mask, x_far 1.0 / 0.8)
give the same frame masks as the real-bag study scripts (W3 stage 2) on the real bags.

Needs the study library copied to experiments/real_board_trial/in/w3lib.py (not committed).
    PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/parity_w3.py
"""
import importlib.util
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
os.environ.setdefault('LF_CAMERA_CALIB', str(ROOT / 'src/line_follower/config/calib_real_1204.yaml'))
os.environ.setdefault('LF_X_NEAR', '0.350')

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402

from line_follower import vision  # noqa: E402
from line_follower.perception.rule import RulePerception  # noqa: E402

# the study helpers need only vision; load them without their own experiment imports
src = (HERE / 'in' / 'w3lib.py').read_text()
start = src.index('def board_keep')
stop = src.index('def canny_pair')
ns = {'cv2': cv2, 'np': np, 'vision': vision, 'math': __import__('math')}
exec(src[start:stop], ns)


def w3_stage2(gray, bgr, pitch, x_far):
    line, valid = vision.line_mask_blackhat(gray, pitch, x_far)
    line = vision.remove_thin(line, 3)
    line = ns['component_filter'](line)
    bev_bgr, _ = vision.bev_warp(bgr, pitch, x_far)
    keep, _ = ns['board_keep'](bev_bgr, valid, margin_cm=2.5)
    return ns['component_board_filter'](line, keep, min_inside=0.25), valid


class Node:
    def __init__(self, roi):
        self.values = {'rule.method': 'blackhat', 'rule.thin_open': 3, 'rule.comp_filter': True,
                       'rule.board_mask': True, 'rule.board_margin_cm': 2.5, 'rule.board_min_inside': 0.25,
                       'rule.roi_crop': roi}

    def has_parameter(self, k):
        return k in self.values

    def get_parameter(self, k):
        return SimpleNamespace(value=self.values[k])


def frags(m, v):
    n, _, st, _ = cv2.connectedComponentsWithStats(((m > 0) & (v > 0)).astype(np.uint8), connectivity=8)
    return int((st[1:, cv2.CC_STAT_AREA] >= 16).sum())


def main():
    seg = yaml.safe_load(open(HERE / 'in' / 'segments.yaml', encoding='utf-8'))
    rule = RulePerception(Node(False))
    rule_roi = RulePerception(Node(True))
    pitch = vision.MOUNT_PITCH
    out = {}
    for name in ('teleop_20261204T192753', 'cam_20261204T182612', '20261204T102336_f3d4fa4d'):
        wins = seg['bags'][name]['use']
        res = {x: dict(frames=0, same=0, same_roi=0, frag_w3=[], frag_src=[]) for x in (1.3, 1.0, 0.8)}
        with AnyReader([HERE / 'in' / 'bags' / name]) as r:
            cam = [c for c in r.connections if c.topic == '/camera/image_raw'][0]
            t0 = r.start_time
            for k, (_, t, raw) in enumerate(r.messages(connections=[cam])):
                tr = (t - t0) * 1e-9
                if k % 10 or not any(a <= tr <= b for a, b in wins):
                    continue
                msg = r.deserialize(raw, cam.msgtype)
                img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
                if bgr.shape[:2] != (vision.H, vision.W):
                    bgr = cv2.resize(bgr, (vision.W, vision.H))
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                for x in (1.3, 1.0, 0.8):
                    mw, vw = w3_stage2(gray, bgr, pitch, x)
                    o = rule.process(bgr, gray, pitch, x)
                    r_ = res[x]
                    r_['frames'] += 1
                    r_['same'] += int(np.array_equal(mw > 0, o.line > 0))
                    o2 = rule_roi.process(bgr, gray, pitch, x)
                    r_['same_roi'] += int(np.array_equal(mw > 0, o2.line > 0))
                    r_['frag_w3'].append(frags(mw, vw))
                    r_['frag_src'].append(frags(o.line, o.valid))
        out[name] = {str(x): dict(frames=v['frames'], identical_frames=v['same'], identical_frames_roi=v['same_roi'],
                                  frag_mean_w3=float(np.mean(v['frag_w3'])),
                                  frag_mean_src=float(np.mean(v['frag_src'])))
                     for x, v in res.items()}
        print(name, json.dumps(out[name]))
    (HERE / 'out').mkdir(exist_ok=True)
    (HERE / 'out' / 'parity_w3.json').write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    sys.exit(main())
