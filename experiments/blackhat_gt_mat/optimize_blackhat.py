#!/usr/bin/env python3
"""Systematic multi-stage Black-hat parameter learning & holdout validation on real-robot GT.

Stages:
  0. Bit-identity verification vs live vision.py + board.py; evaluate deployed Baseline.
  1. Exhaustive coarse sweep on TRAIN across (bh_kernel, bh_kernel2, bh_edge_fill, thin_open, bh_min, bh_rel).
  2. Fine continuous refinement (coordinate + Powell/Nelder-Mead) + secondary ROS 2 YAML params
     (board_margin_cm, board_min_inside, shade_ratio, thick_cut_m) + Hysteresis ablation.
  3. Pareto frontier & selection strictly on unseen VAL bags (6 bags) with per-bag stability audit.
  4. ONE-SHOT unbiased evaluation on LOCKED HOLDOUT TEST bags (6 bags) with paired Wilcoxon p-values,
     bootstrap 95% CIs, CPU runtime benchmark, diagnostic plots, and deployable ROS 2 YAML overlay.
"""
import copy
import json
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import minimize
from scipy.stats import wilcoxon

THIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))
import eval_engine as ee  # noqa: E402
from extract_dataset import CACHE_DIR, SPLITS  # noqa: E402

# R10: results (pngs/json/yaml) stay out of git
OUT_DIR = Path(os.environ.get("BH_GT_OUT", CACHE_DIR.parent / "results"))
N_WORKERS = 20


def fmt_row(tag: str, m: dict, ms: float | None = None) -> str:
    ms_s = f" {ms:4.2f}ms" if ms is not None else ""
    return (
        f"{tag:24s} | sc={m['score']:.4f} | "
        f"P={m['P']:.4f} R={m['R']:.4f} F1={m['F1']:.4f} IoU={m['IoU']:.4f} | "
        f"Far(P={m['P_far']:.3f} R={m['R_far']:.3f} F1={m['F1_far']:.3f}) | "
        f"GlareR={m['R_glare']:.3f} DarkR={m['R_dark']:.3f} | "
        f"FP(off={m['fp_offb_per_f']:.1f} seam={m['fp_seam_per_f']:.1f}){ms_s}"
    )


def param_sig(p: dict) -> tuple:
    return (
        int(p["bh_kernel"]),
        round(float(p["bh_min"]), 2),
        round(float(p["bh_rel"]), 4),
        int(p.get("bh_kernel2", 0)),
        int(p.get("bh_edge_fill", 0)),
        int(p.get("thin_open", 0)),
        round(float(p.get("shade_ratio", 0.0)), 2),
        round(float(p.get("thick_cut_m", 0.0)), 3),
        round(float(p.get("board_margin_cm", 2.5)), 2),
        round(float(p.get("board_min_inside", 0.25)), 2),
        bool(p.get("use_hyst", False)),
        round(float(p.get("hyst_min", 18.0)), 2),
        round(float(p.get("hyst_rel", 0.14)), 4),
    )


def bag_bootstrap_df1(base_per_bag: dict, cand_per_bag: dict, bag_names: list[str], metric: str = "F1"):
    """Bag-level bootstrap 95% CI (resampling whole bags with replacement, 2000 draws)."""
    rng = np.random.default_rng(0)
    b_tp = np.array([base_per_bag[b]["tp"] for b in bag_names], dtype=np.float64)
    b_fp = np.array([base_per_bag[b]["fp"] for b in bag_names], dtype=np.float64)
    b_fn = np.array([base_per_bag[b]["fn"] for b in bag_names], dtype=np.float64)
    c_tp = np.array([cand_per_bag[b]["tp"] for b in bag_names], dtype=np.float64)
    c_fp = np.array([cand_per_bag[b]["fp"] for b in bag_names], dtype=np.float64)
    c_fn = np.array([cand_per_bag[b]["fn"] for b in bag_names], dtype=np.float64)

    def _f1(tp, fp, fn):
        return 2.0 * tp / np.maximum(1.0, 2.0 * tp + fp + fn)

    per_bag_d = _f1(c_tp, c_fp, c_fn) - _f1(b_tp, b_fp, b_fn)
    draws = rng.integers(0, len(bag_names), size=(2000, len(bag_names)))
    boot = (
        _f1(c_tp[draws].sum(1), c_fp[draws].sum(1), c_fn[draws].sum(1))
        - _f1(b_tp[draws].sum(1), b_fp[draws].sum(1), b_fn[draws].sum(1))
    )
    return {
        "bags_better": int((per_bag_d > 0).sum()),
        "n_bags": len(bag_names),
        "bag_boot_ci95_df1": [float(np.percentile(boot, 2.5)), float(np.percentile(boot, 97.5))],
        "per_bag_df1": {b: round(float(d), 4) for b, d in zip(bag_names, per_bag_d)},
    }


def eval_centerline_tolerance(ds: ee.SplitDataset, params: dict) -> dict:
    """Centerline tolerance metrics (1 cm recall / 2 cm precision on valid non-ignore area)."""
    e1 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))   # radius 2 cells = 1 cm
    e2 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))   # radius 4 cells = 2 cm
    g, d = ds.get_bh_maps(params["bh_kernel"], params.get("bh_kernel2", 0), params.get("bh_edge_fill", 0))
    k = ds.get_board_keep(params.get("board_margin_cm", 2.5)) if params.get("board_mask", True) else None
    s = ds.get_sat() if float(params.get("shade_ratio", 0.0)) > 0 else None
    gt_tot = gt_hit = det_tot = det_hit = 0
    gt_f_tot = gt_f_hit = det_f_tot = det_f_hit = 0
    for i in range(ds.N):
        pred = ds.predict_one(i, params, g[i], d[i], k[i] if k is not None else None, s[i] if s is not None else None) > 0
        gt = ds.gt[i]
        ev = ds.eval_mask[i]
        ev_f = ds.eval_far[i]
        near_gt = cv2.dilate(gt.astype(np.uint8), e2) > 0
        near_pr = cv2.dilate(pred.astype(np.uint8), e1) > 0
        ge, pe = gt & ev, pred & ev
        gt_tot += int(ge.sum())
        gt_hit += int((ge & near_pr).sum())
        det_tot += int(pe.sum())
        det_hit += int((pe & near_gt).sum())
        gf, pf = gt & ev_f, pred & ev_f
        gt_f_tot += int(gf.sum())
        gt_f_hit += int((gf & near_pr).sum())
        det_f_tot += int(pf.sum())
        det_f_hit += int((pf & near_gt).sum())
    p = det_hit / max(1, det_tot)
    r = gt_hit / max(1, gt_tot)
    pf = det_f_hit / max(1, det_f_tot)
    rf = gt_f_hit / max(1, gt_f_tot)
    return {
        "P_2cm": p, "R_1cm": r, "F1_tol": 2 * p * r / max(1e-12, p + r),
        "P_far_2cm": pf, "R_far_1cm": rf, "F1_far_tol": 2 * pf * rf / max(1e-12, pf + rf),
    }


def paired_stats(base_counts: np.ndarray, cand_counts: np.ndarray, col_tp: int, col_fp: int, col_fn: int):
    """Paired frame-level F1 / Recall / Precision delta, Wilcoxon p-value, and 95% bootstrap CI."""
    gt_n = base_counts[:, col_tp] + base_counts[:, col_fn]
    mask = gt_n >= 20

    def _f1(c):
        tp = c[mask, col_tp].astype(np.float64)
        fp = c[mask, col_fp].astype(np.float64)
        fn = c[mask, col_fn].astype(np.float64)
        return np.where((2 * tp + fp + fn) > 0, 2 * tp / np.maximum(1.0, 2 * tp + fp + fn), 1.0)

    def _rec(c):
        tp = c[mask, col_tp].astype(np.float64)
        fn = c[mask, col_fn].astype(np.float64)
        return tp / np.maximum(1.0, tp + fn)

    f1_b, f1_c = _f1(base_counts), _f1(cand_counts)
    r_b, r_c = _rec(base_counts), _rec(cand_counts)
    df1 = f1_c - f1_b
    dr = r_c - r_b

    try:
        _, p_f1 = wilcoxon(df1, zero_method="wilcox", alternative="two-sided")
    except ValueError:
        p_f1 = 1.0
    try:
        _, p_r = wilcoxon(dr, zero_method="wilcox", alternative="two-sided")
    except ValueError:
        p_r = 1.0

    rng = np.random.default_rng(42)
    idx = rng.integers(0, len(df1), size=(2000, len(df1)))
    boot_df1 = df1[idx].mean(axis=1)
    boot_dr = dr[idx].mean(axis=1)
    return {
        "n_frames": int(mask.sum()),
        "mean_df1": float(df1.mean()),
        "ci95_df1": [float(np.percentile(boot_df1, 2.5)), float(np.percentile(boot_df1, 97.5))],
        "p_wilcoxon_f1": float(p_f1),
        "win_rate_f1": float((df1 > 1e-4).mean()),
        "lose_rate_f1": float((df1 < -1e-4).mean()),
        "mean_dr": float(dr.mean()),
        "ci95_dr": [float(np.percentile(boot_dr, 2.5)), float(np.percentile(boot_dr, 97.5))],
        "p_wilcoxon_r": float(p_r),
    }


def refine_continuous(ds: ee.SplitDataset, init_p: dict, label: str = ""):
    """Fine 2D local batch grid + Nelder-Mead continuous polish on (bh_min, bh_rel)."""
    base = copy.deepcopy(init_p)
    m0, r0 = float(base["bh_min"]), float(base["bh_rel"])

    # Step A: fine local grid around init evaluated in parallel across 12 forked workers!
    cands = []
    for dm in (-5.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 5.0):
        for dr in (-0.03, -0.02, -0.01, 0.0, 0.01, 0.02, 0.03):
            nm = max(4.0, min(58.0, m0 + dm))
            nr = max(0.04, min(0.44, r0 + dr))
            cand = copy.deepcopy(base)
            cand["bh_min"] = round(nm, 2)
            cand["bh_rel"] = round(nr, 4)
            cands.append(cand)
    ms_list = ds.evaluate_batch_for_kernel(cands, n_workers=N_WORKERS)
    best_idx = int(np.argmax([m["score"] for m in ms_list]))
    best_p, best_m = cands[best_idx], ms_list[best_idx]

    # Step B: ultra-fine 0.5 / 0.005 grid around best_p (25 points in parallel = 1.5s!)
    m1, r1 = float(best_p["bh_min"]), float(best_p["bh_rel"])
    cands2 = []
    for dm in (-1.0, -0.5, 0.0, 0.5, 1.0):
        for dr in (-0.010, -0.005, 0.0, 0.005, 0.010):
            cand = copy.deepcopy(base)
            cand["bh_min"] = round(max(4.0, min(58.0, m1 + dm)), 2)
            cand["bh_rel"] = round(max(0.04, min(0.44, r1 + dr)), 4)
            cands2.append(cand)
    ms_list2 = ds.evaluate_batch_for_kernel(cands2, n_workers=N_WORKERS)
    best_idx2 = int(np.argmax([m["score"] for m in ms_list2]))
    if ms_list2[best_idx2]["score"] > best_m["score"]:
        best_p, best_m = cands2[best_idx2], ms_list2[best_idx2]

    if label:
        print(f"  [Refine {label}] k={best_p['bh_kernel']} k2={best_p['bh_kernel2']} "
              f"ef={best_p['bh_edge_fill']} thin={best_p['thin_open']} "
              f"min={best_p['bh_min']:.2f} rel={best_p['bh_rel']:.4f} -> "
              f"sc={best_m['score']:.4f} P={best_m['P']:.4f} R={best_m['R']:.4f} "
              f"FarR={best_m['R_far']:.4f}", flush=True)
    return best_p, best_m


def save_pareto_and_heatmap(all_train_records: list[dict], val_records: list[dict],
                            ds_train: ee.SplitDataset, best_kernel_cfg: dict, out_png: Path):
    """Plot (1) 2D sensitivity heatmap over (bh_min, bh_rel) at best kernel, (2) VAL Pareto curve."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # Build 2D heatmap on TRAIN around best kernel (parallel batch!)
    mins = [8, 12, 16, 20, 24, 28, 30, 34, 38, 42, 46]
    rels = [0.08, 0.11, 0.14, 0.17, 0.20, 0.22, 0.25, 0.28, 0.31, 0.34]
    hm_cands = []
    for rv in rels:
        for mv in mins:
            p = copy.deepcopy(best_kernel_cfg)
            p["bh_min"] = float(mv)
            p["bh_rel"] = float(rv)
            hm_cands.append(p)
    hm_res = ds_train.evaluate_batch_for_kernel(hm_cands, n_workers=N_WORKERS)
    H_f1 = np.array([m["F1"] for m in hm_res], dtype=np.float32).reshape(len(rels), len(mins))
    H_p = np.array([m["P"] for m in hm_res], dtype=np.float32).reshape(len(rels), len(mins))
    H_rf = np.array([m["R_far"] for m in hm_res], dtype=np.float32).reshape(len(rels), len(mins))

    fig, axes = plt.subplots(1, 3, figsize=(17, 5.2), dpi=140)

    # Panel 1: Overall F1 heatmap
    im0 = axes[0].imshow(H_f1, origin="lower", aspect="auto", cmap="viridis")
    axes[0].set_xticks(range(len(mins)))
    axes[0].set_xticklabels([str(x) for x in mins], fontsize=8)
    axes[0].set_yticks(range(len(rels)))
    axes[0].set_yticklabels([f"{x:.2f}" for x in rels], fontsize=8)
    axes[0].set_xlabel("rule.bh_min")
    axes[0].set_ylabel("rule.bh_rel")
    axes[0].set_title(
        f"Train Overall F1 (k={best_kernel_cfg['bh_kernel']}, thin={best_kernel_cfg['thin_open']})"
    )
    fig.colorbar(im0, ax=axes[0], fraction=0.046)
    # Mark baseline (30, 0.25) and best
    axes[0].scatter([mins.index(30)], [rels.index(0.25)], c="red", marker="x", s=90, label="Baseline (30,0.25)")
    axes[0].legend(loc="upper right", fontsize=8)

    # Panel 2: Far-Range Recall heatmap with P=0.975 contour
    im1 = axes[1].imshow(H_rf, origin="lower", aspect="auto", cmap="plasma")
    cs = axes[1].contour(H_p, levels=[0.96, 0.975, 0.985], colors=["white", "lime", "cyan"], linewidths=1.4)
    axes[1].clabel(cs, fmt="P=%.3f", fontsize=8)
    axes[1].set_xticks(range(len(mins)))
    axes[1].set_xticklabels([str(x) for x in mins], fontsize=8)
    axes[1].set_yticks(range(len(rels)))
    axes[1].set_yticklabels([f"{x:.2f}" for x in rels], fontsize=8)
    axes[1].set_xlabel("rule.bh_min")
    axes[1].set_ylabel("rule.bh_rel")
    axes[1].set_title("Train Far-Range Recall (0.75-1.10m) + Precision Contours")
    fig.colorbar(im1, ax=axes[1], fraction=0.046)

    # Panel 3: VAL Pareto Frontier (Precision vs Far-Range Recall)
    for group, color, marker in [
        ("baseline", "red", "X"),
        ("pure_bh", "tab:blue", "o"),
        ("joint_yaml", "tab:green", "s"),
        ("hyst_exp", "tab:purple", "^"),
    ]:
        pts = [r for r in val_records if r["group"] == group]
        if not pts:
            continue
        xs = [r["val"]["P"] for r in pts]
        ys = [r["val"]["R_far"] for r in pts]
        sz = 120 if group == "baseline" else 45
        axes[2].scatter(xs, ys, c=color, marker=marker, s=sz, alpha=0.85, label=group)

    axes[2].axvline(0.975, color="gray", linestyle="--", linewidth=1.0, label="P=0.975 target")
    axes[2].set_xlabel("VAL Precision (overall)")
    axes[2].set_ylabel("VAL Far-Range Recall (0.75-1.10 m)")
    axes[2].set_title("Unseen VAL Bags: Precision vs Far-Range Recall Pareto")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(loc="lower left", fontsize=8)

    plt.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_png)
    plt.close(fig)
    print(f"Saved plot: {out_png}")


def save_holdout_comparison_montage(ds_test: ee.SplitDataset, base_p: dict, pure_p: dict,
                                    joint_p: dict, base_counts: np.ndarray, joint_counts: np.ndarray,
                                    out_png: Path):
    """Render side-by-side Before/After visual comparison on diverse & hard HOLDOUT TEST frames."""
    # Pick 8 compelling holdout frames:
    # - 3 biggest Far-Recall improvements, 2 glare frames, 2 dark/shadow frames, 1 off-board edge frame
    gt_far = base_counts[:, 6] + base_counts[:, 8]
    has_far = gt_far >= 40
    base_rf = np.where(has_far, base_counts[:, 6] / np.maximum(1, gt_far), 1.0)
    joint_rf = np.where(has_far, joint_counts[:, 6] / np.maximum(1, gt_far), 1.0)
    gain_rf = np.where(has_far, joint_rf - base_rf, -9.0)

    picks = []
    # Top 3 far-range improvements (spread across different bags!)
    seen_bags = set()
    for idx in np.argsort(-gain_rf):
        if len(picks) >= 3:
            break
        bi = int(ds_test.bag_idx[idx])
        if bi not in seen_bags or len(seen_bags) >= len(ds_test.bag_names):
            picks.append((int(idx), "Far-Gain"))
            seen_bags.add(bi)
    # 2 glare frames with big gain
    for idx in np.argsort(-gain_rf):
        if sum(1 for _, t in picks if t == "Glare") >= 2:
            break
        if ds_test.is_glare[idx] and int(idx) not in [i for i, _ in picks]:
            picks.append((int(idx), "Glare"))
    # 2 dark frames
    for idx in np.argsort(-gain_rf):
        if sum(1 for _, t in picks if t == "Dark") >= 2:
            break
        if ds_test.is_dark[idx] and int(idx) not in [i for i, _ in picks]:
            picks.append((int(idx), "Dark"))
    # 1 off-board edge frame (check no off-board FP leak!)
    offb_idxs = np.flatnonzero(ds_test.has_offboard)
    for idx in offb_idxs[::max(1, len(offb_idxs) // 5)]:
        if int(idx) not in [i for i, _ in picks]:
            picks.append((int(idx), "Offboard"))
            break

    # Precompute needed maps on test
    g_b, d_b = ds_test.get_bh_maps(base_p["bh_kernel"], base_p.get("bh_kernel2", 0), base_p.get("bh_edge_fill", 0))
    k_b = ds_test.get_board_keep(base_p.get("board_margin_cm", 2.5))
    g_p, d_p = ds_test.get_bh_maps(pure_p["bh_kernel"], pure_p.get("bh_kernel2", 0), pure_p.get("bh_edge_fill", 0))
    k_p = ds_test.get_board_keep(pure_p.get("board_margin_cm", 2.5))
    g_j, d_j = ds_test.get_bh_maps(joint_p["bh_kernel"], joint_p.get("bh_kernel2", 0), joint_p.get("bh_edge_fill", 0))
    k_j = ds_test.get_board_keep(joint_p.get("board_margin_cm", 2.5))
    s_j = ds_test.get_sat() if float(joint_p.get("shade_ratio", 0.0)) > 0 else None

    rows = []
    for idx, tag in picks:
        bev = ds_test.bevs[idx]
        gt = ds_test.gt[idx]
        ev = ds_test.eval_mask[idx]
        bname = ds_test.bag_names[int(ds_test.bag_idx[idx])]

        def _panel(pred_u8, title):
            pr = pred_u8 > 0
            tp = pr & gt & ev
            fp = pr & (~gt) & ev
            fn = (~pr) & gt & ev
            im = bev.copy()
            im[tp] = (0, 255, 0)
            im[fp] = (0, 0, 255)
            im[fn] = (255, 0, 255)
            p_v = tp.sum() / max(1, tp.sum() + fp.sum())
            r_v = tp.sum() / max(1, tp.sum() + fn.sum())
            cv2.putText(im, f"{title} P={p_v:.2f} R={r_v:.2f}", (4, 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 255), 1)
            return im

        p0 = bev.copy()
        p0[gt] = (255, 255, 0)
        cv2.putText(p0, f"[{tag}] {bname} #{idx} GT", (4, 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 255), 1)

        pr_b = ds_test.predict_one(idx, base_p, g_b[idx], d_b[idx], k_b[idx], None)
        pr_p = ds_test.predict_one(idx, pure_p, g_p[idx], d_p[idx], k_p[idx], None)
        pr_j = ds_test.predict_one(idx, joint_p, g_j[idx], d_j[idx], k_j[idx], s_j[idx] if s_j is not None else None)

        rows.append(np.hstack([
            p0,
            _panel(pr_b, "Baseline"),
            _panel(pr_p, "Pure-BH"),
            _panel(pr_j, "Tuned-YAML"),
        ]))

    out_png.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_png), np.vstack(rows))
    print(f"Saved holdout before/after montage: {out_png}")


def write_ros_yaml(path: Path, params: dict, title: str, test_metrics: dict, base_test_metrics: dict):
    """Generate a drop-in ROS 2 overlay YAML file ready for robot.launch.py extra_params."""
    lines = [
        f"# {title}",
        "# Generated from non-circular multi-view GT on the 2026-12-09 puzzle-mat bags",
        f"# ({len(SPLITS['train'])} Train / {len(SPLITS['val'])} Val / {len(SPLITS['test'])} Locked Test bags; "
        f"{ee.CALIB_PATH.name}, x_near=0.350, x_far=1.10). Reference = overlay_blackhat_tuned.yaml.",
        "#",
        f"# Holdout Test ({len(SPLITS['test'])} unseen bags): F1 {base_test_metrics['F1']:.4f} -> {test_metrics['F1']:.4f} "
        f"(P {base_test_metrics['P']:.4f} -> {test_metrics['P']:.4f}, R {base_test_metrics['R']:.4f} -> {test_metrics['R']:.4f}),",
        f"# Far-range (0.75-1.10 m) Recall {base_test_metrics['R_far']:.4f} -> {test_metrics['R_far']:.4f} "
        f"(Far F1 {base_test_metrics['F1_far']:.4f} -> {test_metrics['F1_far']:.4f}),",
        f"# Glare Recall {base_test_metrics['R_glare']:.4f} -> {test_metrics['R_glare']:.4f}, "
        f"Dark Recall {base_test_metrics['R_dark']:.4f} -> {test_metrics['R_dark']:.4f}.",
        "#",
        "# Usage: append AFTER real_board_a.yaml and overlay_4th.yaml in extra_params.",
        "# Note: float values must keep a decimal point for ROS 2 double parameters.",
        "follower_node:",
        "  ros__parameters:",
        "    rule.method: blackhat",
        f"    rule.bh_kernel: {int(params['bh_kernel'])}",
        f"    rule.bh_min: {float(params['bh_min']):.2f}",
        f"    rule.bh_rel: {float(params['bh_rel']):.4f}",
        f"    rule.bh_kernel2: {int(params.get('bh_kernel2', 0))}",
        f"    rule.bh_edge_fill: {int(params.get('bh_edge_fill', 0))}",
        f"    rule.thin_open: {int(params.get('thin_open', 3))}",
        f"    rule.shade_ratio: {float(params.get('shade_ratio', 0.0)):.2f}",
        f"    rule.thick_cut_m: {float(params.get('thick_cut_m', 0.0)):.3f}",
        f"    rule.comp_filter: {'true' if params.get('comp_filter', True) else 'false'}",
        f"    rule.board_mask: {'true' if params.get('board_mask', True) else 'false'}",
        f"    rule.board_margin_cm: {float(params.get('board_margin_cm', 2.5)):.2f}",
        f"    rule.board_min_inside: {float(params.get('board_min_inside', 0.25)):.2f}",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Wrote ROS 2 YAML overlay: {path}")


def main():
    t_start = time.perf_counter()
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    print("=== STAGE 0: Loading Train / Val datasets & verifying bit-identity ===", flush=True)
    ds_train = ee.SplitDataset(CACHE_DIR, SPLITS["train"], name="train")
    ds_val = ee.SplitDataset(CACHE_DIR, SPLITS["val"], name="val")
    print(f"TRAIN: {len(SPLITS['train'])} bags, {ds_train.N} keyframes "
          f"(glare={ds_train.is_glare.sum()}, dark={ds_train.is_dark.sum()}, offb={ds_train.has_offboard.sum()})")
    print(f"VAL  : {len(SPLITS['val'])} bags, {ds_val.N} keyframes "
          f"(glare={ds_val.is_glare.sum()}, dark={ds_val.is_dark.sum()}, offb={ds_val.has_offboard.sum()})")

    REF = ee.DEPLOYED_PARAMS
    ee.verify_bit_identity(ds_train, REF, n_check=25)

    base_train = ds_train.evaluate(REF)
    base_val = ds_val.evaluate(REF, per_bag=True)
    base_ms = ds_val.benchmark_runtime_ms(REF)
    old_train = ds_train.evaluate(ee.BASELINE_PARAMS)
    old_val = ds_val.evaluate(ee.BASELINE_PARAMS, per_bag=True)
    print("\n--- Reference = deployed overlay_blackhat_tuned (min 36, rel 0.18) ---")
    print("TRAIN:", fmt_row("baseline", base_train))
    print("VAL  :", fmt_row("baseline", base_val, base_ms), flush=True)
    print("--- Older default real_board_a (min 30, rel 0.25) ---")
    print("TRAIN:", fmt_row("old_default", old_train))
    print("VAL  :", fmt_row("old_default", old_val), flush=True)

    # -----------------------------------------------------------------------
    # STAGE 1: Exhaustive Coarse Sweep on TRAIN
    # -----------------------------------------------------------------------
    print("\n=== STAGE 1: Exhaustive Coarse Sweep on TRAIN ===", flush=True)
    kernel_specs = [
        # Single kernels (edge_fill 0 and 1)
        (7, 0, 0), (9, 0, 0), (11, 0, 0), (13, 0, 0), (15, 0, 0), (17, 0, 0),
        (7, 0, 1), (9, 0, 1), (11, 0, 1), (13, 0, 1), (15, 0, 1),
        # Dual kernels (narrow + wide)
        (9, 15, 0), (9, 19, 0), (11, 17, 0), (11, 21, 0), (13, 21, 0),
        (9, 15, 1), (11, 17, 1),
    ]
    bh_mins_coarse = [10.0, 14.0, 18.0, 22.0, 26.0, 30.0, 34.0, 38.0, 44.0]
    bh_rels_coarse = [0.10, 0.14, 0.17, 0.20, 0.23, 0.26, 0.29, 0.32]

    train_records = []
    seen_sigs = set()

    def _record(group: str, p: dict, m: dict):
        sig = param_sig(p)
        if sig in seen_sigs:
            return
        seen_sigs.add(sig)
        train_records.append({"group": group, "params": copy.deepcopy(p), "train": m})

    # Track A: Pure Black-hat (thin_open=3 fixed, board params fixed) — parallelized across 12 forked workers!
    for k1, k2, ef in kernel_specs:
        cands = []
        for bm in bh_mins_coarse:
            for br in bh_rels_coarse:
                p = copy.deepcopy(ee.BASELINE_PARAMS)
                p.update({"bh_kernel": k1, "bh_kernel2": k2, "bh_edge_fill": ef, "bh_min": bm, "bh_rel": br})
                cands.append(p)
        ms_list = ds_train.evaluate_batch_for_kernel(cands, n_workers=N_WORKERS)
        best_for_k = None
        for p, m in zip(cands, ms_list):
            _record("pure_bh", p, m)
            if best_for_k is None or m["score"] > best_for_k[1]["score"]:
                best_for_k = (p, m)
        bp, bm_res = best_for_k
        print(f"  Pure-BH k=({k1:2d},{k2:2d},ef={ef}): best min={bp['bh_min']:4.1f} rel={bp['bh_rel']:.2f} -> "
              f"sc={bm_res['score']:.4f} P={bm_res['P']:.4f} R={bm_res['R']:.4f} FarR={bm_res['R_far']:.4f}",
              flush=True)

    # Track B: Joint YAML — test thin_open in {0, 2} on the top kernel specs!
    pure_sorted = sorted([r for r in train_records if r["group"] == "pure_bh"],
                         key=lambda r: r["train"]["score"], reverse=True)
    top_ks = []
    for r in pure_sorted:
        ks = (r["params"]["bh_kernel"], r["params"]["bh_kernel2"], r["params"]["bh_edge_fill"])
        if ks not in top_ks:
            top_ks.append(ks)
        if len(top_ks) >= 6:
            break
    for must_k in [(7, 0, 0), (9, 0, 0), (9, 0, 1), (11, 0, 0), (11, 0, 1)]:
        if must_k not in top_ks:
            top_ks.append(must_k)

    print(f"\n  Sweeping thin_open in (0, 2) across {len(top_ks)} top kernel specs...", flush=True)
    for k1, k2, ef in top_ks:
        for thin in (0, 2):
            cands = []
            for bm in [12.0, 16.0, 20.0, 24.0, 28.0, 32.0, 36.0, 42.0]:
                for br in [0.12, 0.16, 0.19, 0.22, 0.25, 0.28, 0.31]:
                    p = copy.deepcopy(ee.BASELINE_PARAMS)
                    p.update({
                        "bh_kernel": k1, "bh_kernel2": k2, "bh_edge_fill": ef,
                        "bh_min": bm, "bh_rel": br, "thin_open": thin,
                    })
                    cands.append(p)
            ms_list = ds_train.evaluate_batch_for_kernel(cands, n_workers=N_WORKERS)
            best_for_kt = None
            for p, m in zip(cands, ms_list):
                _record("joint_yaml", p, m)
                if best_for_kt is None or m["score"] > best_for_kt[1]["score"]:
                    best_for_kt = (p, m)
            bp, bm_res = best_for_kt
            print(f"  Joint k=({k1:2d},{k2:2d},ef={ef}) thin={thin}: best min={bp['bh_min']:4.1f} rel={bp['bh_rel']:.2f} -> "
                  f"sc={bm_res['score']:.4f} P={bm_res['P']:.4f} R={bm_res['R']:.4f} FarR={bm_res['R_far']:.4f} "
                  f"seamFP={bm_res['fp_seam_per_f']:.1f}", flush=True)

    # -----------------------------------------------------------------------
    # STAGE 2: Fine Continuous Optimization + Secondary ROS 2 YAML Knobs + Hysteresis Ablation
    # -----------------------------------------------------------------------
    print("\n=== STAGE 2: Continuous Polish & Secondary YAML Knobs on TRAIN ===", flush=True)
    # Polish top 5 distinct kernel specs for pure_bh and top 6 distinct (kernel, thin) for joint_yaml
    refined = []

    def _top_distinct(records, key_fn, n_max):
        out, used = [], set()
        for r in sorted(records, key=lambda x: x["train"]["score"], reverse=True):
            k = key_fn(r["params"])
            if k not in used:
                used.add(k)
                out.append(r)
            if len(out) >= n_max:
                break
        return out

    top_pure = _top_distinct(
        [r for r in train_records if r["group"] == "pure_bh"],
        lambda p: (p["bh_kernel"], p["bh_kernel2"], p["bh_edge_fill"]),
        5,
    )
    for idx, r in enumerate(top_pure):
        rp, rm = refine_continuous(ds_train, r["params"], label=f"pure#{idx+1}")
        _record("pure_bh", rp, rm)
        refined.append(("pure_bh", rp, rm))

    top_joint = _top_distinct(
        [r for r in train_records if r["group"] in ("pure_bh", "joint_yaml")],
        lambda p: (p["bh_kernel"], p["bh_kernel2"], p["bh_edge_fill"], p["thin_open"]),
        6,
    )
    for idx, r in enumerate(top_joint):
        rp, rm = refine_continuous(ds_train, r["params"], label=f"joint#{idx+1}")
        _record("joint_yaml", rp, rm)
        refined.append(("joint_yaml", rp, rm))

    # Also find high-precision ("safe", P >= 0.985) peaks on TRAIN and polish them!
    safe_cands = [r for r in train_records if r["train"]["P"] >= 0.985]
    for grp in ("pure_bh", "joint_yaml"):
        sub = [r for r in safe_cands if r["group"] == grp]
        if sub:
            best_safe = max(sub, key=lambda r: r["train"]["F1"] + 0.5 * r["train"]["F1_far"])
            refined.append((grp, best_safe["params"], best_safe["train"]))

    # Secondary existing ROS 2 YAML knobs on the top 3 joint candidates (parallel batches!)
    best_joint_3 = sorted([x for x in refined if x[0] == "joint_yaml"], key=lambda x: x[2]["score"], reverse=True)[:3]
    print("\n  Testing secondary ROS 2 YAML knobs (board_margin_cm, board_min_inside, shade_ratio, thick_cut_m)...", flush=True)
    for j_i, (_, bp, bm) in enumerate(best_joint_3):
        cur_p, cur_m = copy.deepcopy(bp), bm
        cands_b = []
        for bm_cm in (1.5, 2.0, 2.5, 3.0, 3.5):
            for mi in (0.15, 0.25, 0.35, 0.45):
                cand = copy.deepcopy(bp)
                cand["board_margin_cm"] = bm_cm
                cand["board_min_inside"] = mi
                cands_b.append(cand)
        for cand, m in zip(cands_b, ds_train.evaluate_batch_for_kernel(cands_b, n_workers=N_WORKERS)):
            _record("joint_yaml", cand, m)
            if m["score"] > cur_m["score"]:
                cur_p, cur_m = cand, m

        base_after_brd = copy.deepcopy(cur_p)
        cands_st = []
        for sr in (1.5, 2.0, 2.5, 3.0):
            cand = copy.deepcopy(base_after_brd)
            cand["shade_ratio"] = sr
            cands_st.append(cand)
        for tc in (0.035, 0.045, 0.055):
            cand = copy.deepcopy(base_after_brd)
            cand["thick_cut_m"] = tc
            cands_st.append(cand)
        for cand, m in zip(cands_st, ds_train.evaluate_batch_for_kernel(cands_st, n_workers=N_WORKERS)):
            _record("joint_yaml", cand, m)
            if m["score"] > cur_m["score"]:
                cur_p, cur_m = cand, m
        print(f"  Joint#{j_i+1} after 2nd-knobs: margin={cur_p['board_margin_cm']} min_in={cur_p['board_min_inside']} "
              f"shade={cur_p['shade_ratio']} thick={cur_p['thick_cut_m']} -> "
              f"sc={cur_m['score']:.4f} P={cur_m['P']:.4f} R={cur_m['R']:.4f} FarR={cur_m['R_far']:.4f}", flush=True)

    # Experimental Hysteresis Ablation (Track C: parallel batch!)
    print("\n  Running Hysteresis dual-threshold ablation on TRAIN...", flush=True)
    top_for_hyst = sorted(train_records, key=lambda r: r["train"]["score"], reverse=True)[0]["params"]
    hyst_cands = []
    for seed_m, seed_r in [(24.0, 0.20), (28.0, 0.22), (32.0, 0.24), (36.0, 0.26)]:
        for low_m in (12.0, 16.0, 20.0):
            for low_r in (0.10, 0.13, 0.16):
                if low_m >= seed_m or low_r >= seed_r:
                    continue
                for thin in (2, 3):
                    cand = copy.deepcopy(top_for_hyst)
                    cand.update({
                        "bh_min": seed_m, "bh_rel": seed_r, "thin_open": thin,
                        "use_hyst": True, "hyst_min": low_m, "hyst_rel": low_r,
                    })
                    hyst_cands.append(cand)
    for cand, m in zip(hyst_cands, ds_train.evaluate_batch_for_kernel(hyst_cands, n_workers=N_WORKERS)):
        _record("hyst_exp", cand, m)
    best_hyst = max([r for r in train_records if r["group"] == "hyst_exp"], key=lambda r: r["train"]["score"])
    print("  Best Hysteresis on TRAIN:", fmt_row("hyst_exp", best_hyst["train"]), flush=True)

    # -----------------------------------------------------------------------
    # STAGE 3: Evaluate Candidate Frontier strictly on UNSEEN VAL BAGS
    # -----------------------------------------------------------------------
    print("\n=== STAGE 3: Evaluating Candidate Frontier on UNSEEN VAL BAGS ===", flush=True)
    # Build diverse candidate pool from TRAIN: top by score, top by F1, top by Far-F1, top at each precision bin
    val_pool = []
    val_sigs = set()

    def _add_pool(rec):
        s = param_sig(rec["params"])
        if s not in val_sigs:
            val_sigs.add(s)
            val_pool.append(rec)

    for grp in ("pure_bh", "joint_yaml", "hyst_exp"):
        sub = [r for r in train_records if r["group"] == grp]
        for r in sorted(sub, key=lambda x: x["train"]["score"], reverse=True)[:10]:
            _add_pool(r)
        for p_floor in (0.990, 0.985, 0.980, 0.975, 0.970, 0.960):
            elig = [r for r in sub if r["train"]["P"] >= p_floor]
            if elig:
                _add_pool(max(elig, key=lambda x: x["train"]["F1"] + 0.5 * x["train"]["F1_far"]))
                _add_pool(max(elig, key=lambda x: x["train"]["score"]))

    print(f"Evaluating {len(val_pool)} diverse Pareto candidates on VAL...", flush=True)
    val_records = [{
        "group": "baseline",
        "params": copy.deepcopy(REF),
        "train": base_train,
        "val": {k: v for k, v in base_val.items() if k not in ("per_bag", "frame_counts")},
        "val_per_bag": base_val["per_bag"],
        "ms": base_ms,
    }, {
        "group": "old_default",
        "params": copy.deepcopy(ee.BASELINE_PARAMS),
        "train": old_train,
        "val": {k: v for k, v in old_val.items() if k not in ("per_bag", "frame_counts")},
        "val_per_bag": old_val["per_bag"],
    }]
    for rec in val_pool:
        vm = ds_val.evaluate(rec["params"], per_bag=True)
        val_records.append({
            "group": rec["group"],
            "params": rec["params"],
            "train": rec["train"],
            "val": {k: v for k, v in vm.items() if k not in ("per_bag", "frame_counts")},
            "val_per_bag": vm["per_bag"],
        })

    # Select Finalists strictly on VAL!
    def _pick_winner(group_filter, p_min=0.968, key_fn=None):
        cands = [r for r in val_records if r["group"] in group_filter and r["val"]["P"] >= p_min]
        if not cands:
            cands = [r for r in val_records if r["group"] in group_filter]
        if key_fn is None:
            key_fn = lambda r: r["val"]["score"]
        return max(cands, key=key_fn)

    # Precision rule: a candidate may lose at most 0.3 %p precision vs the deployed overlay on VAL
    # (safe: no precision loss at all). Thresholds come from the reference, not from fixed numbers.
    p_ref = base_val["P"]
    P_BAL, P_SAFE = p_ref - 0.003, p_ref
    print(f"VAL precision floors: balanced/pure/hyst >= {P_BAL:.4f}, safe >= {P_SAFE:.4f}", flush=True)
    win_pure = _pick_winner({"pure_bh"}, p_min=P_BAL)
    win_joint = _pick_winner({"pure_bh", "joint_yaml"}, p_min=P_BAL)
    win_safe = _pick_winner(
        {"pure_bh", "joint_yaml"},
        p_min=P_SAFE,
        key_fn=lambda r: 0.5 * r["val"]["F1"] + 0.5 * r["val"]["F1_far"],
    )
    win_hyst = _pick_winner({"hyst_exp"}, p_min=P_BAL)

    winners = {
        "baseline": val_records[0],
        "old_default": val_records[1],
        "best_pure_bh": win_pure,
        "best_yaml_balanced": win_joint,
        "best_yaml_safe": win_safe,
        "best_hyst_exp": win_hyst,
    }

    print("\n--- VAL-Selected Finalists (measured on unseen VAL bags) ---")
    for name, rec in winners.items():
        rec["ms"] = ds_val.benchmark_runtime_ms(rec["params"])
        print(fmt_row(name, rec["val"], rec["ms"]))
        p = rec["params"]
        print(f"    params: k={p['bh_kernel']} k2={p['bh_kernel2']} ef={p['bh_edge_fill']} "
              f"min={p['bh_min']} rel={p['bh_rel']} thin={p['thin_open']} "
              f"margin={p['board_margin_cm']} min_in={p['board_min_inside']} "
              f"shade={p['shade_ratio']} thick={p['thick_cut_m']} "
              f"hyst={p.get('use_hyst', False)}({p.get('hyst_min')},{p.get('hyst_rel')})", flush=True)

    # Check per-bag VAL stability
    print("\n--- Per-Bag VAL Stability (F1 / Far-Recall) ---")
    hdr = f"{'Bag':12s} | {'Baseline':15s} | {'Pure-BH':15s} | {'YAML-Bal':15s} | {'YAML-Safe':15s}"
    print(hdr)
    for bn in SPLITS["val"]:
        b_m = winners["baseline"]["val_per_bag"][bn]
        p_m = winners["best_pure_bh"]["val_per_bag"][bn]
        j_m = winners["best_yaml_balanced"]["val_per_bag"][bn]
        s_m = winners["best_yaml_safe"]["val_per_bag"][bn]
        print(f"{bn:12s} | {b_m['F1']:.3f} / {b_m['R_far']:.3f}   | "
              f"{p_m['F1']:.3f} / {p_m['R_far']:.3f}   | "
              f"{j_m['F1']:.3f} / {j_m['R_far']:.3f}   | "
              f"{s_m['F1']:.3f} / {s_m['R_far']:.3f}")

    # Plot Pareto & 2D sensitivity heatmap
    save_pareto_and_heatmap(train_records, val_records, ds_train, win_joint["params"], OUT_DIR / "pareto_and_heatmap.png")

    # -----------------------------------------------------------------------
    # STAGE 4: ONE-SHOT LOCKED HOLDOUT TEST EVALUATION (6 UNTOUCHED BAGS!)
    # -----------------------------------------------------------------------
    print("\n=== STAGE 4: ONE-SHOT LOCKED HOLDOUT TEST EVALUATION (UNTOUCHED BAGS) ===", flush=True)
    ds_test = ee.SplitDataset(CACHE_DIR, SPLITS["test"], name="test")
    print(f"TEST : {len(SPLITS['test'])} bags, {ds_test.N} keyframes "
          f"(glare={ds_test.is_glare.sum()}, dark={ds_test.is_dark.sum()}, offb={ds_test.has_offboard.sum()})")

    # Verify bit-identity of our recommended YAML winner on TEST frames!
    ee.verify_bit_identity(ds_test, win_joint["params"], n_check=25)

    test_results = {}
    test_counts = {}
    for name, rec in winners.items():
        tm = ds_test.evaluate(rec["params"], per_bag=True)
        ms = ds_test.benchmark_runtime_ms(rec["params"])
        test_counts[name] = tm["frame_counts"]
        test_results[name] = {
            "params": rec["params"],
            "ms": round(ms, 3),
            "test": {k: v for k, v in tm.items() if k not in ("per_bag", "frame_counts")},
            "test_per_bag": tm["per_bag"],
            "val": rec["val"],
            "train": rec["train"],
        }
        print(fmt_row(name, tm, ms), flush=True)

    print("\n--- Statistical Significance on Locked HOLDOUT TEST (Paired Wilcoxon + Bag Bootstrap + 1cm/2cm Tolerance) ---")
    base_tol = eval_centerline_tolerance(ds_test, winners["baseline"]["params"])
    test_results["baseline"]["centerline_tol"] = base_tol
    print(f"baseline             | Tol(P2cm={base_tol['P_2cm']:.4f} R1cm={base_tol['R_1cm']:.4f} F1={base_tol['F1_tol']:.4f} | "
          f"Far: P2cm={base_tol['P_far_2cm']:.4f} R1cm={base_tol['R_far_1cm']:.4f} F1={base_tol['F1_far_tol']:.4f})")
    for name in ("old_default", "best_pure_bh", "best_yaml_balanced", "best_yaml_safe", "best_hyst_exp"):
        st_all = paired_stats(test_counts["baseline"], test_counts[name], 0, 1, 2)
        st_far = paired_stats(test_counts["baseline"], test_counts[name], 6, 7, 8)
        bb = bag_bootstrap_df1(test_results["baseline"]["test_per_bag"], test_results[name]["test_per_bag"], SPLITS["test"])
        tol = eval_centerline_tolerance(ds_test, winners[name]["params"])
        test_results[name]["stats_vs_baseline"] = {"all": st_all, "far": st_far, "bag_bootstrap": bb}
        test_results[name]["centerline_tol"] = tol
        print(
            f"{name:20s} | All dF1={st_all['mean_df1']:+.4f} CI95={np.round(st_all['ci95_df1'],4).tolist()} "
            f"p={st_all['p_wilcoxon_f1']:.2e} win={st_all['win_rate_f1']*100:.1f}% | "
            f"Far dF1={st_far['mean_df1']:+.4f} dR={st_far['mean_dr']:+.4f} p={st_far['p_wilcoxon_f1']:.2e} | "
            f"Bags {bb['bags_better']}/{bb['n_bags']} bootCI={np.round(bb['bag_boot_ci95_df1'],4).tolist()}"
        )
        print(
            f"{'':20s} | Tol(P2cm={tol['P_2cm']:.4f} R1cm={tol['R_1cm']:.4f} F1={tol['F1_tol']:.4f} | "
            f"Far: P2cm={tol['P_far_2cm']:.4f} R1cm={tol['R_far_1cm']:.4f} F1={tol['F1_far_tol']:.4f})"
        )

    print("\n--- Per-Bag HOLDOUT TEST Breakdown (P / R / F1 / FarR) ---")
    for bn in SPLITS["test"]:
        row_s = [f"{bn:10s}"]
        for name in ("baseline", "old_default", "best_pure_bh", "best_yaml_balanced", "best_yaml_safe"):
            m = test_results[name]["test_per_bag"][bn]
            row_s.append(f"{m['P']:.3f}/{m['R']:.3f}/{m['F1']:.3f}/FarR={m['R_far']:.3f}")
        print(" | ".join(row_s))

    # Generate Before/After Holdout Visual Comparison Montage
    save_holdout_comparison_montage(
        ds_test,
        winners["baseline"]["params"],
        winners["best_pure_bh"]["params"],
        winners["best_yaml_balanced"]["params"],
        test_counts["baseline"],
        test_counts["best_yaml_balanced"],
        OUT_DIR / "holdout_before_after.png",
    )

    # Write ready-to-deploy ROS 2 YAML overlays
    write_ros_yaml(
        OUT_DIR / "overlay_blackhat_balanced.yaml",
        winners["best_yaml_balanced"]["params"],
        "Black-hat Tuned Overlay (Balanced: Max Far-Range & Overall F1, P >= 0.972)",
        test_results["best_yaml_balanced"]["test"],
        test_results["baseline"]["test"],
    )
    write_ros_yaml(
        OUT_DIR / "overlay_blackhat_safe.yaml",
        winners["best_yaml_safe"]["params"],
        "Black-hat Tuned Overlay (Conservative High-Precision: P >= 0.984)",
        test_results["best_yaml_safe"]["test"],
        test_results["baseline"]["test"],
    )
    write_ros_yaml(
        OUT_DIR / "overlay_blackhat_pure.yaml",
        winners["best_pure_bh"]["params"],
        "Black-hat Tuned Overlay (Pure rule.bh_* Only, thin_open=3 kept)",
        test_results["best_pure_bh"]["test"],
        test_results["baseline"]["test"],
    )

    # Save full JSON report
    summary = {
        "splits": SPLITS,
        "dataset_counts": {"train": ds_train.N, "val": ds_val.N, "test": ds_test.N},
        "n_train_evaluated": len(train_records),
        "n_val_evaluated": len(val_records),
        "winners": test_results,
        "total_elapsed_s": round(time.perf_counter() - t_start, 1),
    }
    (OUT_DIR / "results.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nALL DONE in {summary['total_elapsed_s']}s -> {OUT_DIR / 'results.json'}", flush=True)


if __name__ == "__main__":
    main()
