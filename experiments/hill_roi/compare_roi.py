#!/usr/bin/env python3
"""Compare the old (tmp/main_src) and new (this branch) per-frame masks dumped by roi_dump.py (G1).

Inside the ROI (BEV rows of x_near..x_far_flat, all columns) it reports, per bag:
  * mean share of identical cells per frame for the line mask and the valid mask,
  * number of frames whose line/valid share is below 99 %,
  * mean per-frame line-mask IoU,
  * frame count, final map hash and map IoU.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from line_follower import vision


def load(path):
    d = np.load(path)
    n, bh, bw8 = d['line'].shape
    bw = d['bw']
    line = np.unpackbits(d['line'], axis=2)[:, :, :bw].astype(bool)
    valid = np.unpackbits(d['valid'], axis=2)[:, :, :bw].astype(bool)
    return dict(line=line, valid=valid, t=d['t'], view=d['view'], ms=d['ms'], grid=d['grid'],
                map_sha=str(d['map_sha']))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--old', required=True)
    ap.add_argument('--new', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    cut = int((vision.X_FAR - 1.0) / vision.RES)
    res = {}
    for p in sorted(Path(a.old).glob('old_*.npz')):
        bag = p.stem[4:]
        newp = Path(a.new) / f'new_{bag}.npz'
        if not newp.exists():
            continue
        o, n = load(p), load(newp)
        k = min(len(o['t']), len(n['t']))
        ol, nl = o['line'][:k, cut:], n['line'][:k, cut:]
        ov, nv = o['valid'][:k, cut:], n['valid'][:k, cut:]
        line_same = (ol == nl).mean(axis=(1, 2)) if k else np.array([1.0])
        valid_same = (ov == nv).mean(axis=(1, 2)) if k else np.array([1.0])
        inter = (ol & nl).sum(axis=(1, 2))
        union = (ol | nl).sum(axis=(1, 2))
        iou = np.where(union > 0, inter / np.maximum(union, 1), 1.0)
        og, ng = o['grid'] > 0, n['grid'] > 0
        gi = float((og & ng).sum() / max(1, (og | ng).sum()))
        res[bag] = dict(frames=int(k),
                        line_same_mean=float(line_same.mean()),
                        valid_same_mean=float(valid_same.mean()),
                        line_frames_below_99=int((line_same < 0.99).sum()),
                        valid_frames_below_99=int((valid_same < 0.99).sum()),
                        line_iou_mean=float(iou.mean()),
                        line_iou_min=float(iou.min()),
                        map_sha_old=o['map_sha'], map_sha_new=n['map_sha'],
                        map_same=o['map_sha'] == n['map_sha'], map_iou=gi,
                        view_min_old=float(o['view'][:k].min()), view_min_new=float(n['view'][:k].min()),
                        view_shrink_frames_new=int((n['view'][:k] < 1.0 - 0.006).sum()),
                        ms_mean_old=float(o['ms'].mean()), ms_mean_new=float(n['ms'].mean()),
                        ms_p95_old=float(np.percentile(o['ms'], 95)),
                        ms_p95_new=float(np.percentile(n['ms'], 95)))
        print(bag, json.dumps(res[bag], ensure_ascii=False))
    Path(a.out).write_text(json.dumps(res, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
