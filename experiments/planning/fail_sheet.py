#!/usr/bin/env python3
"""Contact sheet of closed-loop failures: for every failed run of a bench output (run with
experiments/planning/run_judge.py so it has a perception log), replay its planner on its log and
draw the map + path just before the robot left the line.

  python3 experiments/planning/fail_sheet.py out/plan_g20c --params src/line_follower/config/rule.yaml --out sheet.png
"""
import argparse
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('batch')
    ap.add_argument('--params', default='src/line_follower/config/rule.yaml')
    ap.add_argument('--back', type=float, default=0.15, help='picture this far before the failure [m]')
    ap.add_argument('--profile', default='', help='only this bench profile')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    tiles = []
    tmp = Path(tempfile.mkdtemp())
    for run in sorted(Path(a.batch).iterdir()):
        rf = run / 'result.json'
        if not rf.is_file() or not (run / 'perception_log/meta.json').is_file():
            continue
        r = json.loads(rf.read_text())
        job = json.loads((run / 'job.json').read_text())
        if r['complete'] or (a.profile and job['profile'] != a.profile):
            continue
        m = re.search(r'at ([0-9.]+)m', r['reason'])
        if not m:
            continue
        s_fail = float(m.group(1))
        planner = next((x.split(':=', 1)[1] for x in job['args'] if x.startswith('planner:=')), 'rule')
        png = tmp / f'{run.name}.png'
        subprocess.run([sys.executable, str(HERE / 't_debug.py'), str(run), '--planner', planner,
                        '--params', a.params, '--s', str(max(0.0, s_fail - a.back)), '--out', str(png)],
                       capture_output=True, check=False)
        if not png.is_file():
            continue
        im = cv2.resize(cv2.imread(str(png)), (360, 360))
        name = Path(job['map']).stem
        cv2.putText(im, f'{run.name} {name} {job["profile"]} fail {s_fail:.2f}', (4, 352),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        tiles.append(im)
    if not tiles:
        print('no failed runs with a perception log')
        return
    cols = 4
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
    cv2.imwrite(a.out, np.vstack(rows))
    print(f'{len(tiles)} tiles -> {a.out}')


if __name__ == '__main__':
    main()
