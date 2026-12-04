#!/usr/bin/env python3
"""Re-measure two cells of RESULT_KC.md 3) with the runtime BEV and the independent KS3 library.

Cells checked (candidate G = calib_real_1205.yaml):
  * T2 horizontal-seam grid spacing, 0.8-1.0 m band, BEV line mask (KC2 table: 20.5 cm).
  * Vertical-seam lateral spacing, 0.8-1.0 m band, raw-image detector (KC2 table: 20.41 cm).

Reads the read-only cached frames under in_calib/.  No writes outside tmp_kcr/.
"""
import importlib.util
import json
import os
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
INC = ROOT / 'experiments/real_calib_commit/in_calib'
CAL = ROOT / 'src/line_follower/config/calib_real_1205.yaml'
sys.path.insert(0, str(INC))
import ks3_lib as L  # noqa: E402

L.CACHE = INC / 'cache'
L.DENSE = INC / 'tmp_ks/dense_B2s'
L.TMP2 = INC / 'tmp_ks2'

os.environ['LF_CAMERA_CALIB'] = str(CAL)
os.environ['LF_X_NEAR'] = '0.350'
os.environ['LF_X_FAR'] = '1.3'
os.environ['LF_Y_HALF'] = '0.8'
sys.path.insert(0, str(ROOT / 'src/line_follower'))
from line_follower import vision as v  # noqa: E402


def load_rm():
    """Import KC2's runtime_measure without running main (it writes only when main runs)."""
    spec = importlib.util.spec_from_file_location(
        'kc2_runtime_measure', ROOT / 'experiments/real_calib_commit/runtime_measure.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    cache = json.load(open(INC / 'cache/index.json'))
    cfg = yaml.safe_load(open(CAL, encoding='utf-8'))
    print(f'calib={v.CALIB_FILE} fx={v.FX} pitch={v.MOUNT_PITCH} x_near={v.X_NEAR}')
    rm = load_rm()
    rm.OUT = ROOT / 'experiments/real_calib_commit/tmp_kcr'

    t2 = rm.t2_bev(v, cache)
    print('T2 BEV 0.8-1.0 cm:', t2['bins']['0.8-1.0']['med'], f"(n={t2['bins']['0.8-1.0']['n']})")

    cam = L.Cam(cfg)
    lat = {}
    for fr in cache:
        th = L.theta_at(cam, L.CFG_BY_BAG[fr['bag']], fr['t_rel'], True)
        r = L.lateral_seam_spacings(cam, L.frame_gray(fr), th)
        if r['bins']['0.8-1.0']['med'] is not None:
            lat.setdefault('0.8-1.0', []).append(r['bins']['0.8-1.0']['med'])
    med = float(np.median(lat['0.8-1.0']))
    print('lateral 0.8-1.0 cm:', round(med, 2), f'(n={len(lat["0.8-1.0"])})')

    out = {'calib': str(CAL), 't2_bev_08_10_cm': t2['bins']['0.8-1.0']['med'],
           'lateral_08_10_cm': med}
    (ROOT / 'experiments/real_calib_commit/tmp_kcr/kcr_remeasure.json').write_text(
        json.dumps(out, indent=1))
    print('target 20.0-20.5 cm:',
          'PASS' if 19.7 <= out['t2_bev_08_10_cm'] <= 20.55
          and 19.9 <= med <= 20.7 else 'CHECK')


if __name__ == '__main__':
    main()
