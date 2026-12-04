#!/usr/bin/env python3
"""Check the 12-05 calibration yaml against the fixed values and the source data (KCR2).

Compares, letter by letter, the values the owner fixed (PROMPT_KC2.txt / RESULT_KS2.md 3절),
the intrinsics in ost.yaml, the pitch derivation (1.0715 - 0.391 deg) and what vision.py loads.
"""
import math
import os
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
YAML = ROOT / 'src/line_follower/config/calib_real_1205.yaml'
OST = ROOT / 'experiments/real_calib_commit/in_calib/in/calib_20261205/ost.yaml'

EXPECT = dict(fx=499.60165, cx=318.08724, cy=250.93945, cam_h=0.1141, cam_x=0.080,
              pitch=0.011877, roll=-0.006789,
              dist=[0.150301, -0.263672, -0.000922, 0.001680, 0.0])


def close(a, b):
    if isinstance(a, list):
        return len(a) == len(b) and all(abs(x - y) < 1e-12 for x, y in zip(a, b))
    return abs(a - b) < 1e-12


def main():
    calib = yaml.safe_load(YAML.read_text(encoding='utf-8'))
    ok = True
    for key, want in EXPECT.items():
        got = calib.get(key)
        same = got is not None and close(got, want)
        ok &= same
        print(f'{key}: yaml={got!r} expected={want!r} {"OK" if same else "DIFF"}')

    ost = yaml.safe_load(OST.read_text(encoding='utf-8'))
    k = ost['camera_matrix']['data']
    d = ost['distortion_coefficients']['data']
    checks = [('ost fx', k[0], calib['fx']), ('ost cx', k[2], calib['cx']),
              ('ost cy', k[5], calib['cy']), ('ost dist', d, calib['dist'])]
    for name, a, b in checks:
        same = close(a, b)
        ok &= same
        print(f'{name}: {a!r} vs yaml {b!r} {"OK" if same else "DIFF"}')

    deg = 1.0715 - 0.391
    rad = math.radians(deg)
    same = abs(rad - calib['pitch']) < 1e-6
    ok &= same
    print(f'pitch: 1.0715-0.391={deg:.4f} deg = {rad:.9f} rad vs yaml '
          f'{calib["pitch"]:.9f} {"OK" if same else "DIFF"}')

    code = '''import json, sys
from line_follower import vision as v
print(json.dumps({"fx": v.FX, "cx": v.CX, "cy": v.CY, "cam_h": v.CAM_H,
 "cam_x": v.CAM_X, "pitch": v.MOUNT_PITCH, "roll": v.MOUNT_ROLL, "dist": list(v._DIST)}))'''
    import json
    import subprocess
    env = dict(os.environ, LF_CAMERA_CALIB=str(YAML), PYTHONPATH=str(ROOT / 'src/line_follower'))
    got = json.loads(subprocess.check_output([sys.executable, '-c', code], env=env, text=True))
    for key, want in EXPECT.items():
        same = close(got[key], want)
        ok &= same
        print(f'vision.{key}: {got[key]!r} expected={want!r} {"OK" if same else "DIFF"}')

    print('RESULT:', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
