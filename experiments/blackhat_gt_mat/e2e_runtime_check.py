#!/usr/bin/env python3
"""End-to-end check of black-hat configs with the RUNTIME code path against the cached GT.

The fast evaluator (eval_engine) works on cached BEV greys (BEV colour -> grey) and approximates
rule.shade_ratio; it is bit-identical to vision/board only on those cached inputs. This script
instead re-reads each GT keyframe's raw camera image from the bag and runs exactly what
perception/stage.py does on flat ground: grey from the camera image, undistort, then
RulePerception.process(bgr, gray, pitch, x_far) with the config as node parameters.

usage: e2e_runtime_check.py [split ...]      (default: val test)
"""
import concurrent.futures
import json
import sys
from pathlib import Path

import cv2
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))
import gt_builder as gb  # noqa: E402  (sets LF_CAMERA_CALIB / LF_X_NEAR, sys.path)
from extract_dataset import BAG_ROOT, CACHE_DIR, SPLITS  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.perception.rule import RulePerception  # noqa: E402

BASE = {
    "rule.method": "blackhat", "rule.bh_kernel": 9, "rule.bh_min": 36.0, "rule.bh_rel": 0.18,
    "rule.bh_kernel2": 0, "rule.bh_edge_fill": 0, "rule.thin_open": 3, "rule.comp_filter": True,
    "rule.board_mask": True, "rule.board_margin_cm": 2.5, "rule.board_min_inside": 0.25,
    "rule.shade_ratio": 0.0, "rule.fast": True,
}
CONFIGS = {
    "deployed(36/.18)": {},
    "old_default(30/.25)": {"rule.bh_min": 30.0, "rule.bh_rel": 0.25},
    "WINNER": {"rule.bh_edge_fill": 1, "rule.bh_min": 26.0, "rule.bh_rel": 0.21, "rule.shade_ratio": 3.0,
               "rule.board_margin_cm": 1.5, "rule.board_min_inside": 0.15},
    "winner-no-shade": {"rule.bh_edge_fill": 1, "rule.bh_min": 26.0, "rule.bh_rel": 0.21,
                        "rule.board_margin_cm": 1.5, "rule.board_min_inside": 0.15},
    "winner-board-default": {"rule.bh_edge_fill": 1, "rule.bh_min": 26.0, "rule.bh_rel": 0.21,
                             "rule.shade_ratio": 3.0},
    "deployed+shade3": {"rule.shade_ratio": 3.0},
    "pure(ef1 26/.20)": {"rule.bh_edge_fill": 1, "rule.bh_min": 26.0, "rule.bh_rel": 0.20},
}


class _P:
    def __init__(self, v):
        self.value = v


class FakeNode:
    def __init__(self, params):
        self.p = params

    def has_parameter(self, n):
        return n in self.p

    def get_parameter(self, n):
        return _P(self.p[n])


def counts(pred, gt, ev, far_rows):
    tp, fp, fn = pred & gt & ev, pred & ~gt & ev, ~pred & gt & ev
    f = far_rows[:, None]
    return np.array([tp.sum(), fp.sum(), fn.sum(), (tp & f).sum(), (fp & f).sum(), (fn & f).sum()], np.int64)


def run_bag(bag):
    cv2.setNumThreads(1)
    d = np.load(CACHE_DIR / f"{bag}.npz")
    want = {int(f): j for j, f in enumerate(d["frame_ids"])}
    r0 = int(d["r0"])
    gt_all, ign_all = d["gt"] > 0, d["ignore"] > 0
    valid_c = d["valid"] > 0
    rows_m = vision.X_FAR - (np.arange(r0, vision.BH)) * vision.RES
    far_rows = rows_m > 0.75
    percs = {k: RulePerception(FakeNode(dict(BASE, **v))) for k, v in CONFIGS.items()}
    tot = {k: np.zeros(6, np.int64) for k in CONFIGS}
    per_frame = {k: [] for k in CONFIGS}
    valid_mismatch = 0
    idx = -1
    mcap = sorted((BAG_ROOT / bag).glob("*.mcap"))[0]
    for data in gb.iter_topic(mcap, "/camera/image_raw"):
        idx += 1
        j = want.get(idx)
        if j is None:
            continue
        bgr, _ = gb.decode_ros_image(data)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        bgr_u, gray_u = vision.undistort(bgr), vision.undistort(gray)
        ev = valid_c & ~ign_all[j]
        for k, perc in percs.items():
            out = perc.process(bgr_u, gray_u, gb.BASE_PITCH_RAD, gb.X_FAR_EVAL)
            if k == "deployed(36/.18)" and not np.array_equal(out.valid[r0:] > 0, valid_c):
                valid_mismatch += 1
            c = counts(out.line[r0:] > 0, gt_all[j], ev, far_rows)
            tot[k] += c
            per_frame[k].append(c)
    return bag, tot, {k: np.array(v) for k, v in per_frame.items()}, valid_mismatch


def prf(c):
    p = c[0] / max(1, c[0] + c[1])
    r = c[0] / max(1, c[0] + c[2])
    pf = c[3] / max(1, c[3] + c[4])
    rf = c[3] / max(1, c[3] + c[5])
    f1 = 2 * p * r / max(1e-12, p + r)
    f1f = 2 * pf * rf / max(1e-12, pf + rf)
    return p, r, f1, pf, rf, f1f


def main():
    splits = sys.argv[1:] or ["val", "test"]
    bags = [b for s in splits for b in SPLITS[s]]
    with concurrent.futures.ProcessPoolExecutor(max_workers=len(bags)) as ex:
        res = {b: (t, pf, vm) for b, t, pf, vm in ex.map(run_bag, bags)}
    report = {}
    for s in splits:
        print(f"\n=== {s}: {SPLITS[s]} (runtime RulePerception.process on raw frames) ===")
        print(f"{'config':22s} |   P      R      F1   | farP   farR   farF1 | FP/frame")
        for k in CONFIGS:
            c = sum(res[b][0][k] for b in SPLITS[s])
            n = sum(len(res[b][1][k]) for b in SPLITS[s])
            p, r, f1, pf, rf, f1f = prf(c)
            print(f"{k:22s} | {p:.4f} {r:.4f} {f1:.4f} | {pf:.4f} {rf:.4f} {f1f:.4f} | {c[1]/max(1,n):5.1f}")
            report.setdefault(s, {})[k] = {"P": p, "R": r, "F1": f1, "P_far": pf, "R_far": rf, "F1_far": f1f,
                                           "fp_per_frame": c[1] / max(1, n)}
        for b in SPLITS[s]:
            row = [f"  {b:10s}"]
            for k in ("deployed(36/.18)", "WINNER"):
                p, r, f1, *_ = prf(res[b][0][k])
                row.append(f"{k[:8]} P={p:.3f} R={r:.3f} F1={f1:.3f}")
            print(" | ".join(row))
        print("  valid-mask mismatch frames (runtime vs cache):", sum(res[b][2] for b in SPLITS[s]))
    out = CACHE_DIR.parent / "results" / "e2e_runtime_check.json"
    out.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("->", out)


if __name__ == "__main__":
    main()
