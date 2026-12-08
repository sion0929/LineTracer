#!/usr/bin/env python3
"""Fast, bit-identical evaluation engine for real-robot Black-hat + post-filter perception.

Precomputes:
  - Per-frame geometry masks (near: x<=0.75m, far: x>0.75m, eval_mask: valid & ~ignore)
  - Per-margin_cm `board_keep` masks (bit-identical to board.board_filter_fast, 20x faster!)
  - Per-(bh_kernel, bh_kernel2, bh_edge_fill) `ground` & `diff` arrays (so sweeping bh_min/bh_rel
    across hundreds of combinations is instantaneous!)
"""
import math
import multiprocessing as mp
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

# Set OpenCV single-threaded BEFORE any call so forked worker pools never inherit OpenCV/TBB thread locks!
cv2.setNumThreads(1)

REPO_ROOT = Path(__file__).resolve().parents[2]
PKG_DIR = REPO_ROOT / "src/line_follower"

# 2026-12-09 mat bags: self-calibrated mount (pitch 1.19 deg, roll -0.41 deg, yaw +1.72 deg)
CALIB_PATH = Path(os.environ.get("BH_GT_CALIB", PKG_DIR / "config/calib_real_1209_mat.yaml"))
if not CALIB_PATH.exists():
    raise FileNotFoundError(CALIB_PATH)
os.environ["LF_CAMERA_CALIB"] = str(CALIB_PATH)
os.environ["LF_X_NEAR"] = "0.350"
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from line_follower import vision  # noqa: E402
from line_follower.perception import board  # noqa: E402


# Baseline deployed real-robot parameters (real_board_a.yaml + rule.yaml defaults)
BASELINE_PARAMS = {
    "bh_kernel": 9,
    "bh_min": 30.0,
    "bh_rel": 0.25,
    "bh_kernel2": 0,
    "bh_edge_fill": 0,
    "thin_open": 3,
    "shade_ratio": 0.0,
    "thick_cut_m": 0.0,
    "max_width_m": 0.0,
    "comp_filter": True,
    "board_mask": True,
    "board_margin_cm": 2.5,
    "board_min_inside": 0.25,
    # Optional experimental (0 / False in pure ROS-2 YAML mode)
    "use_hyst": False,
    "hyst_min": 18.0,
    "hyst_rel": 0.14,
}

# What the robot ran on 2026-12-09 (overlay_blackhat_tuned.yaml on top of real_board_a.yaml).
# This is the reference every candidate must beat; BASELINE_PARAMS is kept as the older default.
DEPLOYED_PARAMS = dict(BASELINE_PARAMS, bh_min=36.0, bh_rel=0.18)


def compute_bh_maps_one(gray: np.ndarray, valid: np.ndarray, kernel: int, kernel2: int, edge_fill: int):
    """Exact math of vision.blackhat_bev returning (ground, diff) float32 arrays."""
    seen = valid > 0
    h, w = gray.shape
    if not seen.any():
        z = np.zeros((h, w), np.float32)
        return z, z
    k_ctx = 2 * max(int(kernel), int(kernel2 or 0)) + 2
    rows_seen = np.flatnonzero(seen.any(axis=1))
    r0, r1 = max(0, int(rows_seen[0]) - k_ctx), min(h, int(rows_seen[-1]) + 1 + k_ctx)
    g_sub = gray[r0:r1]
    s_sub = seen[r0:r1]

    fill = g_sub.copy()
    if edge_fill and not s_sub.all():
        _, lab = cv2.distanceTransformWithLabels(
            (~s_sub).astype(np.uint8), cv2.DIST_L2, 3, labelType=cv2.DIST_LABEL_PIXEL
        )
        vals = np.zeros(int(lab.max()) + 1, g_sub.dtype)
        vals[lab[s_sub]] = g_sub[s_sub]
        fill[~s_sub] = vals[lab[~s_sub]]
    else:
        fill[~s_sub] = int(np.median(g_sub[s_sub]))

    disc = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(kernel), int(kernel)))
    ground_sub = cv2.morphologyEx(fill, cv2.MORPH_CLOSE, disc).astype(np.float32)
    if kernel2 and int(kernel2) > int(kernel):
        disc2 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(kernel2), int(kernel2)))
        ground_sub = np.maximum(
            ground_sub, cv2.morphologyEx(fill, cv2.MORPH_CLOSE, disc2).astype(np.float32)
        )
    diff_sub = ground_sub - fill.astype(np.float32)

    ground = np.zeros((h, w), np.float32)
    diff = np.zeros((h, w), np.float32)
    ground[r0:r1] = ground_sub
    diff[r0:r1] = diff_sub
    return ground, diff


def apply_hysteresis_fast(seed_u8: np.ndarray, diff: np.ndarray, ground: np.ndarray,
                          seen: np.ndarray, low_min: float, low_rel: float):
    weak = (((diff > low_min) & (diff > low_rel * ground)) & seen).astype(np.uint8)
    weak = np.maximum(weak, (seed_u8 > 0).astype(np.uint8))
    n, lab = cv2.connectedComponents(weak, connectivity=8)
    if n <= 1:
        return seed_u8
    keep = np.zeros(n, dtype=bool)
    keep[lab[seed_u8 > 0]] = True
    keep[0] = False
    return np.where(keep[lab], 255, 0).astype(np.uint8)


def f_beta(p: float, r: float, beta: float = 0.75) -> float:
    b2 = beta * beta
    den = b2 * p + r
    return (1.0 + b2) * p * r / den if den > 1e-12 else 0.0


class SplitDataset:
    """In-memory dataset for one split (train, val, or test) with lazy precomputation caches."""

    def __init__(self, cache_dir: Path, bag_names: list[str], name: str = "split"):
        self.name = name
        self.bag_names = list(bag_names)
        bevs_l, grays_l, gt_l, ign_l, brd_l = [], [], [], [], []
        glare_l, dark_l, offb_l, bag_idx_l = [], [], [], []
        self.valid = None
        self.r0 = None

        for bi, bn in enumerate(bag_names):
            d = np.load(cache_dir / f"{bn}.npz")
            if self.valid is None:
                self.valid = d["valid"]
                self.r0 = int(d["r0"])
            bevs_l.append(d["bevs"])
            grays_l.append(d["grays"])
            gt_l.append(d["gt"])
            ign_l.append(d["ignore"])
            brd_l.append(d["board"])
            glare_l.append(d["is_glare"])
            dark_l.append(d["is_dark"])
            offb_l.append(d["has_offboard"])
            bag_idx_l.append(np.full(len(d["bevs"]), bi, dtype=np.int32))

        self.bevs = np.concatenate(bevs_l, axis=0)
        self.grays = np.concatenate(grays_l, axis=0)
        self.gt = np.concatenate(gt_l, axis=0) > 0
        self.ignore = np.concatenate(ign_l, axis=0) > 0
        self.board = np.concatenate(brd_l, axis=0) > 0
        self.is_glare = np.concatenate(glare_l, axis=0)
        self.is_dark = np.concatenate(dark_l, axis=0)
        self.has_offboard = np.concatenate(offb_l, axis=0)
        self.bag_idx = np.concatenate(bag_idx_l, axis=0)

        self.N, self.H, self.W = self.grays.shape
        self.seen = self.valid > 0
        self.eval_mask = self.seen[None, :, :] & (~self.ignore)

        # Row distance masks: near <= 0.75 m, far > 0.75 m
        rows_m = vision.X_FAR - (self.r0 + np.arange(self.H, dtype=np.float32)) * vision.RES
        self.near_rows = rows_m <= 0.75
        self.far_rows = rows_m > 0.75
        self.eval_near = self.eval_mask & self.near_rows[None, :, None]
        self.eval_far = self.eval_mask & self.far_rows[None, :, None]

        # Precompute HSV saturation map for shade_ratio ablation (computed lazily)
        self._sat_cache = None
        # Caches:
        #   margin_cm -> (N, H, W) uint8 board_keep
        self._board_keep_cache = {}
        #   (kernel, kernel2, edge_fill) -> (ground (N,H,W) f32, diff (N,H,W) f32)
        self._bh_cache = {}

    def get_board_keep(self, margin_cm: float) -> np.ndarray:
        key = round(float(margin_cm), 3)
        arr = self._board_keep_cache.get(key)
        if arr is None:
            arr = np.empty((self.N, self.H, self.W), dtype=np.uint8)
            for i in range(self.N):
                k_mask, _ = board.board_keep(self.bevs[i], self.valid, margin_cm=key)
                arr[i] = k_mask
            self._board_keep_cache[key] = arr
        return arr

    def get_sat(self) -> np.ndarray:
        if self._sat_cache is None:
            arr = np.empty((self.N, self.H, self.W), dtype=np.uint8)
            for i in range(self.N):
                b = self.bevs[i]
                mx = b.max(axis=2).astype(np.float32)
                mn = b.min(axis=2).astype(np.float32)
                arr[i] = np.clip(255.0 * (mx - mn) / (mx + 1.0), 0, 255).astype(np.uint8)
            self._sat_cache = arr
        return self._sat_cache

    def get_bh_maps(self, kernel: int, kernel2: int, edge_fill: int):
        key = (int(kernel), int(kernel2), int(edge_fill))
        pair = self._bh_cache.get(key)
        if pair is None:
            g_arr = np.empty((self.N, self.H, self.W), dtype=np.float32)
            d_arr = np.empty((self.N, self.H, self.W), dtype=np.float32)
            for i in range(self.N):
                g, d = compute_bh_maps_one(self.grays[i], self.valid, key[0], key[1], key[2])
                g_arr[i] = g
                d_arr[i] = d
            if len(self._bh_cache) >= 4:
                self._bh_cache.pop(next(iter(self._bh_cache)))
            self._bh_cache[key] = (g_arr, d_arr)
            pair = (g_arr, d_arr)
        return pair

    def predict_one(self, i: int, params: dict, ground_i: np.ndarray, diff_i: np.ndarray,
                    keep_board_i: np.ndarray | None, sat_i: np.ndarray | None) -> np.ndarray:
        seen = self.seen
        bh_min = float(params["bh_min"])
        bh_rel = float(params["bh_rel"])
        line = (((diff_i > bh_min) & (diff_i > bh_rel * ground_i)) & seen).astype(np.uint8) * 255

        if params.get("use_hyst", False):
            line = apply_hysteresis_fast(
                line, diff_i, ground_i, seen,
                float(params.get("hyst_min", 18.0)),
                float(params.get("hyst_rel", 0.14)),
            )

        max_w = float(params.get("max_width_m", 0.0))
        if max_w > 0.0:
            line = vision.remove_wide(line, max_w)

        thick = float(params.get("thick_cut_m", 0.0))
        if thick > 0.0:
            line = vision.cut_thick(line, thick)

        shade = float(params.get("shade_ratio", 0.0))
        if shade > 0.0 and sat_i is not None:
            gmask = seen & (line == 0)
            if gmask.any():
                gmed = float(np.median(sat_i[gmask]))
                if gmed >= 255.0 * 0.06:
                    line = np.where(sat_i.astype(np.float32) > shade * gmed, 0, line).astype(np.uint8)

        thin = int(params.get("thin_open", 0))
        if thin > 1:
            line = vision.remove_thin(line, thin)

        if params.get("comp_filter", True):
            line = board.component_filter_fast(line)

        if params.get("board_mask", True) and keep_board_i is not None:
            line = board.component_board_filter_fast(
                line, keep_board_i, min_inside=float(params.get("board_min_inside", 0.25))
            )
        return line

    def evaluate(self, params: dict, per_bag: bool = False, n_workers: int = 12) -> dict:
        """Evaluate `params` across all frames in this split (single-threaded, fork-safe!)."""
        k1 = int(params["bh_kernel"])
        k2 = int(params.get("bh_kernel2", 0))
        ef = int(params.get("bh_edge_fill", 0))
        grounds, diffs = self.get_bh_maps(k1, k2, ef)

        keeps = self.get_board_keep(float(params.get("board_margin_cm", 2.5))) if params.get("board_mask", True) else None
        sats = self.get_sat() if float(params.get("shade_ratio", 0.0)) > 0.0 else None

        counts = np.zeros((self.N, 11), dtype=np.int64)
        for i in range(self.N):
            pred = self.predict_one(
                i, params, grounds[i], diffs[i],
                keeps[i] if keeps is not None else None,
                sats[i] if sats is not None else None,
            ) > 0
            gt = self.gt[i]
            ev = self.eval_mask[i]
            ev_n = self.eval_near[i]
            ev_f = self.eval_far[i]
            brd = self.board[i]

            p_ev = pred & ev
            g_ev = gt & ev
            tp = p_ev & g_ev
            fp = p_ev & (~g_ev)
            fn = (~p_ev) & g_ev

            counts[i, 0] = int(tp.sum())
            counts[i, 1] = int(fp.sum())
            counts[i, 2] = int(fn.sum())
            counts[i, 3] = int((tp & ev_n).sum())
            counts[i, 4] = int((fp & ev_n).sum())
            counts[i, 5] = int((fn & ev_n).sum())
            counts[i, 6] = int((tp & ev_f).sum())
            counts[i, 7] = int((fp & ev_f).sum())
            counts[i, 8] = int((fn & ev_f).sum())
            counts[i, 9] = int((fp & (~brd)).sum())
            counts[i, 10] = int((fp & brd).sum())
        return self._summarize_counts(counts, per_bag=per_bag)

    def evaluate_single_thread(self, params: dict, grounds: np.ndarray, diffs: np.ndarray,
                               keeps: np.ndarray | None, sats: np.ndarray | None) -> dict:
        """Fast single-threaded evaluation (meant to be called inside forked worker processes!)."""
        cv2.setNumThreads(1)
        counts = np.zeros((self.N, 11), dtype=np.int64)
        for i in range(self.N):
            pred = self.predict_one(
                i, params, grounds[i], diffs[i],
                keeps[i] if keeps is not None else None,
                sats[i] if sats is not None else None,
            ) > 0
            gt = self.gt[i]
            ev = self.eval_mask[i]
            ev_n = self.eval_near[i]
            ev_f = self.eval_far[i]
            brd = self.board[i]

            p_ev = pred & ev
            g_ev = gt & ev
            tp = p_ev & g_ev
            fp = p_ev & (~g_ev)
            fn = (~p_ev) & g_ev

            counts[i, 0] = int(tp.sum())
            counts[i, 1] = int(fp.sum())
            counts[i, 2] = int(fn.sum())
            counts[i, 3] = int((tp & ev_n).sum())
            counts[i, 4] = int((fp & ev_n).sum())
            counts[i, 5] = int((fn & ev_n).sum())
            counts[i, 6] = int((tp & ev_f).sum())
            counts[i, 7] = int((fp & ev_f).sum())
            counts[i, 8] = int((fn & ev_f).sum())
            counts[i, 9] = int((fp & (~brd)).sum())
            counts[i, 10] = int((fp & brd).sum())
        return self._summarize_counts(counts)

    def _summarize_counts(self, counts: np.ndarray, per_bag: bool = False) -> dict:
        def _agg(mask=None):
            c = counts if mask is None else counts[mask]
            s = c.sum(axis=0)
            tp, fp, fn = int(s[0]), int(s[1]), int(s[2])
            p = tp / max(1, tp + fp)
            r = tp / max(1, tp + fn)
            f1 = 2 * p * r / max(1e-12, p + r)
            iou = tp / max(1, tp + fp + fn)
            f075 = f_beta(p, r, 0.75)

            tpn, fpn, fnn = int(s[3]), int(s[4]), int(s[5])
            pn = tpn / max(1, tpn + fpn)
            rn = tpn / max(1, tpn + fnn)
            f1n = 2 * pn * rn / max(1e-12, pn + rn)

            tpf, fpf, fnf = int(s[6]), int(s[7]), int(s[8])
            pf = tpf / max(1, tpf + fpf)
            rf = tpf / max(1, tpf + fnf)
            f1f = 2 * pf * rf / max(1e-12, pf + rf)
            f075f = f_beta(pf, rf, 0.75)

            nf = max(1, len(c))
            return {
                "P": p, "R": r, "F1": f1, "IoU": iou, "F075": f075,
                "P_near": pn, "R_near": rn, "F1_near": f1n,
                "P_far": pf, "R_far": rf, "F1_far": f1f, "F075_far": f075f,
                "fp_offb_per_f": float(s[9]) / nf,
                "fp_seam_per_f": float(s[10]) / nf,
                "tp": tp, "fp": fp, "fn": fn,
            }

        overall = _agg()
        glare_m = _agg(self.is_glare) if self.is_glare.any() else overall
        dark_m = _agg(self.is_dark) if self.is_dark.any() else overall

        gt_cnt = counts[:, 0] + counts[:, 2]
        pred_cnt = counts[:, 0] + counts[:, 1]
        has_gt = gt_cnt >= 30
        if has_gt.any():
            f_p = np.where(pred_cnt[has_gt] > 0, counts[has_gt, 0] / np.maximum(1, pred_cnt[has_gt]), 1.0)
            f_r = counts[has_gt, 0] / gt_cnt[has_gt]
            f_f1 = np.where((f_p + f_r) > 0, 2 * f_p * f_r / np.maximum(1e-12, f_p + f_r), 0.0)
            p05_f1 = float(np.percentile(f_f1, 5))
            mean_f1 = float(f_f1.mean())
            p05_p = float(np.percentile(f_p, 5))
            p05_r = float(np.percentile(f_r, 5))
        else:
            p05_f1 = mean_f1 = p05_p = p05_r = 0.0

        p_pen = 4.0 * max(0.0, 0.968 - overall["P"]) + 2.0 * max(0.0, 0.955 - overall["P_far"])
        offb_pen = 0.002 * max(0.0, overall["fp_offb_per_f"] - 1.5)
        score = (
            0.45 * overall["F075"]
            + 0.35 * overall["F075_far"]
            + 0.10 * glare_m["F075"]
            + 0.10 * dark_m["F075"]
            - p_pen
            - offb_pen
        )
        res = {
            "score": float(score),
            "P": overall["P"], "R": overall["R"], "F1": overall["F1"], "IoU": overall["IoU"], "F075": overall["F075"],
            "P_near": overall["P_near"], "R_near": overall["R_near"], "F1_near": overall["F1_near"],
            "P_far": overall["P_far"], "R_far": overall["R_far"], "F1_far": overall["F1_far"],
            "P_glare": glare_m["P"], "R_glare": glare_m["R"], "F1_glare": glare_m["F1"],
            "P_dark": dark_m["P"], "R_dark": dark_m["R"], "F1_dark": dark_m["F1"],
            "fp_offb_per_f": overall["fp_offb_per_f"], "fp_seam_per_f": overall["fp_seam_per_f"],
            "frame_mean_F1": mean_f1, "frame_p05_F1": p05_f1, "frame_p05_P": p05_p, "frame_p05_R": p05_r,
            "tp": overall["tp"], "fp": overall["fp"], "fn": overall["fn"],
        }
        if per_bag:
            res["per_bag"] = {bn: _agg(self.bag_idx == bi) for bi, bn in enumerate(self.bag_names)}
            res["frame_counts"] = counts
        return res

    def evaluate_batch_for_kernel(self, params_list: list[dict], n_workers: int = 12) -> list[dict]:
        """Evaluate a batch of configs sharing the SAME (bh_kernel, bh_kernel2, bh_edge_fill) across forked workers!"""
        if not params_list:
            return []
        p0 = params_list[0]
        grounds, diffs = self.get_bh_maps(int(p0["bh_kernel"]), int(p0.get("bh_kernel2", 0)), int(p0.get("bh_edge_fill", 0)))
        # Precompute all needed board_keep & sat caches BEFORE fork so children share read-only memory!
        margins = sorted({round(float(p.get("board_margin_cm", 2.5)), 3) for p in params_list if p.get("board_mask", True)})
        for m in margins:
            self.get_board_keep(m)
        need_sat = any(float(p.get("shade_ratio", 0.0)) > 0.0 for p in params_list)
        sats = self.get_sat() if need_sat else None

        global _FORK_CTX
        _FORK_CTX = (self, grounds, diffs, sats)
        ctx = mp.get_context("fork")
        with ctx.Pool(processes=min(n_workers, len(params_list))) as pool:
            out = pool.map(_fork_eval_one, params_list, chunksize=max(1, len(params_list) // (n_workers * 2)))
        _FORK_CTX = None
        return out

    def benchmark_runtime_ms(self, params: dict, n_frames: int = 120) -> float:
        """Measure true end-to-end single-threaded perception time (vision.blackhat_bev + post-filters)."""
        idxs = np.linspace(0, self.N - 1, min(n_frames, self.N), dtype=int)
        k1 = int(params["bh_kernel"])
        bh_min = float(params["bh_min"])
        bh_rel = float(params["bh_rel"])
        k2 = int(params.get("bh_kernel2", 0))
        ef = int(params.get("bh_edge_fill", 0))
        thin = int(params.get("thin_open", 0))
        comp_on = bool(params.get("comp_filter", True))
        board_on = bool(params.get("board_mask", True))
        margin_cm = float(params.get("board_margin_cm", 2.5))
        min_in = float(params.get("board_min_inside", 0.25))
        thick = float(params.get("thick_cut_m", 0.0))

        # Warmup
        for i in idxs[:5]:
            _ = vision.blackhat_bev(self.grays[i], self.valid, k1, bh_min, bh_rel, k2, ef)

        t0 = time.perf_counter()
        for i in idxs:
            line = vision.blackhat_bev(self.grays[i], self.valid, k1, bh_min, bh_rel, k2, ef)
            if thick > 0.0:
                line = vision.cut_thick(line, thick)
            if thin > 1:
                line = vision.remove_thin(line, thin)
            labels = None
            if comp_on:
                line, labels = board.component_filter_fast(line, return_labels=True)
            if board_on:
                line = board.board_filter_fast(
                    line, self.bevs[i], self.valid, margin_cm=margin_cm, min_inside=min_in, labels=labels
                )
        return (time.perf_counter() - t0) * 1000.0 / len(idxs)


_FORK_CTX = None


def _fork_eval_one(params: dict) -> dict:
    ds, grounds, diffs, sats = _FORK_CTX
    keeps = ds._board_keep_cache[round(float(params.get("board_margin_cm", 2.5)), 3)] if params.get("board_mask", True) else None
    sat = sats if float(params.get("shade_ratio", 0.0)) > 0.0 else None
    return ds.evaluate_single_thread(params, grounds, diffs, keeps, sat)


def verify_bit_identity(ds: SplitDataset, params: dict, n_check: int = 20):
    """Assert that cached fast evaluation matches exact rule.py / vision.py / board.py bit-for-bit."""
    grounds, diffs = ds.get_bh_maps(params["bh_kernel"], params.get("bh_kernel2", 0), params.get("bh_edge_fill", 0))
    keeps = ds.get_board_keep(params.get("board_margin_cm", 2.5)) if params.get("board_mask", True) else None
    idxs = np.linspace(0, ds.N - 1, min(n_check, ds.N), dtype=int)
    for i in idxs:
        fast_out = ds.predict_one(i, params, grounds[i], diffs[i], keeps[i] if keeps is not None else None, None)
        ref = vision.blackhat_bev(
            ds.grays[i], ds.valid, params["bh_kernel"], params["bh_min"], params["bh_rel"],
            params.get("bh_kernel2", 0), params.get("bh_edge_fill", 0)
        )
        if params.get("thin_open", 0) > 1:
            ref = vision.remove_thin(ref, params["thin_open"])
        labels = None
        if params.get("comp_filter", True):
            ref, labels = board.component_filter_fast(ref, return_labels=True)
        if params.get("board_mask", True):
            ref = board.board_filter_fast(
                ref, ds.bevs[i], ds.valid,
                margin_cm=params.get("board_margin_cm", 2.5),
                min_inside=params.get("board_min_inside", 0.25),
                labels=labels,
            )
        if not np.array_equal(fast_out, ref):
            diff_px = int((fast_out != ref).sum())
            raise AssertionError(f"Bit-identity mismatch at frame {i}: {diff_px} pixels differ!")
    print(f"[VERIFIED] Fast evaluator is 100% bit-identical to runtime vision.py + board.py on {len(idxs)} frames!")
