"""Load a prepared run: bag extract (bagio.py) + reference line (gt_path.py) + finish position.

DATA defaults to ~/lf_ctrl_corner/data (outside git, R10); override with env LF_CORNER_DATA.
"""
import os
import pickle
from pathlib import Path

import numpy as np

DATA = Path(os.environ.get('LF_CORNER_DATA', Path.home() / 'lf_ctrl_corner' / 'data'))


def finish_s(run, gt):
    """Arc position on the reference of the finish T the planner reported (t_point), else the line end."""
    from gt_path import lateral
    tps = [p[3] for p in run['paths'] if p[3] is not None]
    if not tps:
        return float(np.sum(np.hypot(*np.diff(gt, axis=0).T)))
    _, s = lateral(gt, np.array([tps[0]], float))
    return float(s[0])


def load(name):
    run = pickle.load(open(DATA / f'{name}.pkl', 'rb'))
    gt = np.load(DATA / f'{name}_gt.npz')['gt']
    meta = DATA / f'{name}_meta.npz'
    if meta.exists():
        fs = float(np.load(meta)['finish_s'])
    else:
        fs = finish_s(run, gt)
        np.savez(meta, finish_s=fs)
    return run, gt, fs
