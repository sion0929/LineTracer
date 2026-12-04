#!/usr/bin/env python3
"""Per-stage perception time on one CPU core (real bags, use windows, every 5th frame), and the
fork_deadend judge cost on a drawn fork map. 'before' = the study (W3) filter loops on the full
BEV; 'noroi' = this branch's filters on the full BEV (ROI off); 'A' = with rule.roi_crop; 'lite' = A + rule.board_every 3.
    taskset -c 2 env PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/stage_times.py
"""
import cProfile
import json
import os
import pstats
import time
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
from line_follower.line_map import LineMap  # noqa: E402
from line_follower.perception import board  # noqa: E402

cv2.setNumThreads(1)
src = (HERE / 'in' / 'w3lib.py').read_text()
ns = {'cv2': cv2, 'np': np, 'vision': vision, 'math': __import__('math')}
exec(src[src.index('def board_keep'):src.index('def canny_pair')], ns)
X_FAR = 1.0


def frames(name, every=5, cap=300):
    seg = yaml.safe_load(open(HERE / 'in' / 'segments.yaml', encoding='utf-8'))['bags'][name]['use']
    out = []
    with AnyReader([HERE / 'in' / 'bags' / name]) as r:
        cam = [c for c in r.connections if c.topic == '/camera/image_raw'][0]
        for k, (_, t, raw) in enumerate(r.messages(connections=[cam])):
            tr = (t - r.start_time) * 1e-9
            if k % every or not any(a <= tr <= b for a, b in seg):
                continue
            m = r.deserialize(raw, cam.msgtype)
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else img.copy()
            bgr = vision.undistort(cv2.resize(bgr, (vision.W, vision.H)))
            out.append((bgr, cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)))
            if len(out) >= cap:
                break
    return out


def run(fr, mode, lm):
    T = {k: [] for k in ('blackhat', 'thin', 'fragment', 'board', 'map', 'total')}
    keep_cache, n = None, 0
    pitch = vision.MOUNT_PITCH
    for bgr, gray in fr:
        t0 = time.perf_counter()
        line, valid = vision.line_mask_blackhat(gray, pitch, X_FAR)
        t1 = time.perf_counter()
        box = board.roi_box(valid) if mode in ('A', 'lite') else None
        l, v = (line[box], valid[box]) if box is not None else (line, valid)
        l = vision.remove_thin(l, 3)
        t2 = time.perf_counter()
        l = ns['component_filter'](l) if mode == 'before' else board.component_filter(l)
        t3 = time.perf_counter()
        if mode == 'before':
            bb, _ = vision.bev_warp(bgr, pitch, X_FAR)
            keep, _ = ns['board_keep'](bb, v, margin_cm=2.5)
            l = ns['component_board_filter'](l, keep, 0.25)
        else:
            if mode in ('A', 'noroi') or keep_cache is None or n % 3 == 0:
                bb, _ = vision.bev_warp(bgr, pitch, X_FAR)
                keep_cache, _ = board.board_keep(bb[box] if box is not None else bb, v, margin_cm=2.5)
            n += 1
            l = board.component_board_filter(l, keep_cache, 0.25)
        if box is not None:
            full = np.zeros_like(line)
            full[box] = l
            l = full
        t4 = time.perf_counter()
        lm.update(l, valid, (0.0, 0.0, 0.0))
        t5 = time.perf_counter()
        for k, a, b in (('blackhat', t0, t1), ('thin', t1, t2), ('fragment', t2, t3), ('board', t3, t4),
                        ('map', t4, t5), ('total', t0, t5)):
            T[k].append((b - a) * 1e3)
    return {k: (round(float(np.mean(v)), 2), round(float(np.percentile(v, 95)), 2)) for k, v in T.items()}


def categorize(fr):
    pr = cProfile.Profile()
    pr.enable()
    run(fr, 'A', LineMap())
    pr.disable()
    st = pstats.Stats(pr)
    cat = {'cv2': 0.0, 'numpy': 0.0, 'python': 0.0}
    for (fn, line, name), (cc, nc, tt, ct, callers) in st.stats.items():
        bare = name.strip('<>').split(' ')[-1]
        if fn == '~' and hasattr(cv2, bare):
            cat['cv2'] += tt
        elif fn == '~' or 'numpy' in fn:
            cat['numpy'] += tt
        else:
            cat['python'] += tt
    tot = sum(cat.values())
    top = sorted(((tt, f'{Path(fn).name}:{name}') for (fn, line, name), (cc, nc, tt, ct, _) in st.stats.items()),
                 reverse=True)[:12]
    return {k: round(100 * v / tot, 1) for k, v in cat.items()}, [(round(t * 1e3 / len(fr), 3), n) for t, n in top]


def judge_cost():
    import sys
    sys.path.insert(0, str(ROOT / 'src/line_follower/test'))
    from test_judge_fork import Node, draw, see, fork_node  # noqa: E402
    from line_follower.planning.judge import JudgePlanner  # noqa: E402
    res = {}
    for label, mk in (('갈림 있음', lambda: fork_node()), ('갈림 없음', None)):
        ts = []
        for _ in range(200):
            if mk:
                node = mk()
            else:
                node = Node()
                see(node.map, -0.2, 1.2, -0.6, 0.6)
                draw(node.map, 0.0, 0.0, 1.0, 0.0)
                node.path = [(x, 0.0) for x in np.arange(0.02, 0.86, 0.02)]
            j = JudgePlanner(node, off='fork_deadend')
            t = time.perf_counter()
            j._fork_guard()
            ts.append((time.perf_counter() - t) * 1e3)
        res[label] = (round(float(np.mean(ts)), 3), round(float(np.percentile(ts, 95)), 3))
    return res


def main():
    out = {}
    fr = frames('teleop_20261204T192753') + frames('cam_20261204T182612')
    for mode in ('before', 'noroi', 'A', 'lite'):
        out[mode] = run(fr, mode, LineMap())
        print(mode, out[mode], flush=True)
    out['categories'], out['top'] = categorize(fr)
    print('categories', out['categories'])
    for t in out['top']:
        print('  ', t)
    out['judge_fork_guard_ms'] = judge_cost()
    print('judge', out['judge_fork_guard_ms'])
    out['frames'] = len(fr)
    (HERE / 'out').mkdir(exist_ok=True)
    (HERE / 'stage_times.json').write_text(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
