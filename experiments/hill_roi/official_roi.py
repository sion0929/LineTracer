#!/usr/bin/env python3
"""G4: run the rule perception on the recorded Isaac official_real videos (default rule.yaml).

Same method as experiments/real_board_trial/official_frames.py, but with an explicit video root so
the old (tmp/main_src) and new source trees can be compared. One code version per process.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import yaml

import line_follower.node_core as node_core
from line_follower.perception import make_perception

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DEFAULT_VIDEO = ROOT / 'experiments/hill_delete_v4/in/rbt121/in/runs_video'


def params(presets):
    node_core.ParameterDescriptor = lambda *a, **k: None
    node_core.FloatingPointRange = lambda *a, **k: None
    vals = {}

    class _Decl:
        def declare_parameter(self, name, default=None, *a):
            vals[name] = default
    node_core.declare_follower_parameters(_Decl())
    cfg = Path(node_core.__file__).resolve().parents[1] / 'config'
    vals.update(yaml.safe_load(open(cfg / 'rule.yaml', encoding='utf-8'))['follower_node']['ros__parameters'])
    for f in presets:
        vals.update(yaml.safe_load(open(f, encoding='utf-8'))['follower_node']['ros__parameters'])
    return vals


class Node:
    def __init__(self, values):
        self.values = values

    def has_parameter(self, k):
        return k in self.values

    def get_parameter(self, k):
        return SimpleNamespace(value=self.values[k])

    def get_logger(self):
        return SimpleNamespace(info=print, warning=print)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--preset', nargs='*', default=[])
    ap.add_argument('--video-root', default=str(DEFAULT_VIDEO))
    a = ap.parse_args()
    vals = params(a.preset)
    node = Node(vals)
    plug = make_perception(vals.get('perception', 'rule'), node)
    x_far = min(1.3, float(vals.get('x_far_flat', 1.3)))
    out = {}
    for d in ('AB', 'BA'):
        cap = cv2.VideoCapture(str(Path(a.video_root) / f'V4_official_real_{d}_r101' / 'camera.mp4'))
        h, frags, ms, k = hashlib.sha256(), [], [], 0
        while True:
            ok, bgr = cap.read()
            if not ok:
                break
            k += 1
            if k % 2:
                continue
            bgr = cv2.resize(bgr, (640, 480)) if bgr.shape[:2] != (480, 640) else bgr
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            t = time.perf_counter()
            o = plug.process(bgr, gray, 0.0, x_far)
            ms.append((time.perf_counter() - t) * 1e3)
            h.update(np.packbits(o.line > 0).tobytes())
            m = ((o.line > 0) & (o.valid > 0)).astype(np.uint8)
            _, _, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
            frags.append(int((st[1:, cv2.CC_STAT_AREA] >= 16).sum()))
        out[d] = dict(frames=len(ms), mask_sha=h.hexdigest()[:16],
                      frags_mean=round(float(np.mean(frags)), 3) if frags else None,
                      ms_mean=round(float(np.mean(ms)), 2) if ms else None,
                      ms_p95=round(float(np.percentile(ms, 95)), 2) if ms else None)
        print(a.label, d, json.dumps(out[d]), flush=True)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
