#!/usr/bin/env python3
"""Black-hat alone vs black-hat gated by a learned line model (hybrid rule_gated), on val frames,
clean and under real-camera image defects (robustness_offline.py cases).

    PYTHONPATH=src/line_follower python3 experiments/eval/gate_compare.py --models V5-NearB320-Isaac V6-NearB320FP-Isaac [--onnx path ...]
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'experiments/eval'))
import offline_recognition as R  # noqa: E402
import robustness_offline as RO  # noqa: E402
from line_follower.perception import make_perception  # noqa: E402

BH = {'rule.method': 'blackhat', 'rule.bh_kernel': 9, 'rule.bh_min': 30.0, 'rule.bh_rel': 0.25}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--models', nargs='*', default=[])
    ap.add_argument('--onnx', nargs='*', default=[])
    ap.add_argument('--maps', type=int, default=25)
    ap.add_argument('--frames', type=int, default=6)
    a = ap.parse_args()
    plugins = [('blackhat', make_perception('rule', R.FakeNode(dict(BH))))]
    paths = [(m, str(R.MODELS / f'{m}.onnx')) for m in a.models] + [(Path(p).stem, p) for p in a.onnx]
    for name, path in paths:
        params = dict(BH, **{'depth.model_path': path, 'depth.splat': 'close', 'depth.use_pitch': False,
                             'hybrid.mode': 'rule_gated', 'hybrid.gate_px': 2})
        plugins.append((f'bh+{name}', make_perception('hybrid', R.FakeNode(params))))
    tot, n = RO.run(plugins, a.maps, a.frames)
    print(f'{n} frames, P / R')
    names = [p for p, _ in plugins]
    print('| case | ' + ' | '.join(names) + ' |')
    print('|---|' + '---|' * len(names))
    for c in RO.CASES:
        print(f'| {c[0]} {c[1] if c[1] is not None else ""} | ' + ' | '.join(
            f'{tot[(p, c)][0] / max(1, tot[(p, c)][1]):.3f} / {tot[(p, c)][2] / max(1, tot[(p, c)][3]):.3f}' for p in names) + ' |')


if __name__ == '__main__':
    main()
