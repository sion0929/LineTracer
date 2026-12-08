#!/usr/bin/env python3
"""Open-loop replay: a bag's /lf/pose + /lf/path through the package control code -> compare with its /cmd_vel.

  python3 experiments/control/corner/replay.py RUN.pkl [--overlay a.yaml ...] [--set key=value ...]

RUN.pkl comes from bagio.py. Control ticks run at the bag's /cmd_vel receive times, fed with the latest
pose / path received before each tick (as the split control_node sees them).
"""
import argparse
import pickle
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ctrl_host import MockNode, P6_04_OVERLAYS  # noqa: E402


def parse_set(items):
    out = {}
    for it in items or []:
        k, v = it.split('=', 1)
        try:
            v = float(v) if '.' in v or 'e' in v else int(v)
        except ValueError:
            v = {'true': True, 'false': False}.get(v.lower(), v)
        out[k] = v
    return out


def replay(run, overlays=P6_04_OVERLAYS, override=None, record_limits=False):
    ov = {'start_hold_s': 0.0}
    ov.update(override or {})
    node = MockNode(overlays, ov)
    pose, paths, cmd = run['pose'], run['paths'], run['cmd']
    ip = jp = 0
    out = []
    t_move = cmd[np.argmax(np.abs(cmd[:, 1]) > 1e-4), 0]
    for tc, vb, wb in cmd:
        while ip < len(pose) and pose[ip, 0] <= tc:
            _, _, x, y, yaw, travel, pitch = pose[ip]
            node.t = pose[ip, 0]
            node.set_pose(x, y, yaw, travel, pitch)
            ip += 1
        while jp < len(paths) and paths[jp][0] <= tc:
            node.t = paths[jp][0]
            node.set_path(paths[jp][1], paths[jp][2], paths[jp][3])
            jp += 1
        if tc < t_move - 0.05:
            out.append((tc, vb, wb, 0.0, 0.0))
            continue
        r = node.tick(tc)
        v, w = r if r is not None else (np.nan, np.nan)
        out.append((tc, vb, wb, v, w))
    return np.array(out), node


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--overlay', nargs='*', default=None)
    ap.add_argument('--set', nargs='*')
    a = ap.parse_args()
    run = pickle.load(open(a.run, 'rb'))
    res, node = replay(run, a.overlay if a.overlay is not None else P6_04_OVERLAYS, parse_set(a.set))
    m = res[:, 0] >= res[np.argmax(np.abs(res[:, 1]) > 1e-4), 0]
    dv = np.abs(res[m, 1] - res[m, 3]); dw = np.abs(res[m, 2] - res[m, 4])
    print(f'ticks {m.sum()}  |dv| median {np.nanmedian(dv):.4f} p90 {np.nanpercentile(dv, 90):.4f}  '
          f'|dw| median {np.nanmedian(dw):.4f} p90 {np.nanpercentile(dw, 90):.4f}  '
          f'v within 1 cm/s: {np.nanmean(dv < 0.01) * 100:.1f} %  corr v {np.corrcoef(res[m, 1], np.nan_to_num(res[m, 3]))[0, 1]:.3f}')
    return res


if __name__ == '__main__':
    main()
