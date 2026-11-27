#!/usr/bin/env python3
"""Sweep CPU-only BEV line rules and write results.json and REPORT.md."""
import hashlib
import json
import math
import os
import random
import resource
import sys
from collections import Counter
from pathlib import Path
from time import perf_counter_ns

# Bound native worker pools before importing numerical libraries.
for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
                 "NUMEXPR_NUM_THREADS"):
    os.environ[variable] = "1"
os.environ.pop("LF_X_FAR", None)
sys.dont_write_bytecode = True

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
VISION = ROOT / "src/line_follower/line_follower/vision.py"
sys.path.insert(0, str(VISION.parents[1]))
from line_follower import vision

cv2.setNumThreads(1)
cv2.ocl.setUseOpenCL(False)
SCALES = (1.0, 0.5)
WIDTHS = (0.0, 0.03, 0.05, 0.08)
GROUPS = ("overall", "dark", "normal", "bright", "high-contrast-shadow")
BASELINE = ("global", 0, 0.62, 125.0, 0.0)


def sample(split, maps, frames_per_map, seed):
    folders = sorted((HERE / "data" / split).glob("decoy_*"))
    eligible = [sorted(folder.glob("*.npz")) for folder in folders if folder.is_dir()]
    eligible = [files for files in eligible if len(files) >= frames_per_map]
    if split == "val" and len(eligible) != maps:
        raise ValueError(f"Expected {maps} eligible validation maps, found {len(eligible)}")
    rng = random.Random(seed)
    chosen = sorted(rng.sample(eligible, maps))
    return [path for files in chosen for path in sorted(rng.sample(files, frames_per_map))]


def configurations():
    for ratio in (0.48, 0.55, 0.62, 0.69, 0.76):
        for cap in (105.0, 125.0, 145.0, 255.0):
            for width in WIDTHS:
                yield "global", 0, ratio, cap, width
    for method in ("closing", "box"):
        for kernel in (11, 21, 31):
            for ratio in (0.55, 0.65, 0.75, 0.85, 0.92):
                for width in WIDTHS:
                    yield method, kernel, ratio, None, width


def warp(gray, scale, pitch):
    if scale != 1.0:
        gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return vision.bev_warp(gray, theta=pitch, scale=scale)


def brightness(bev, valid):
    pixels = bev[valid > 0]
    low, median, high = np.percentile(pixels, (10, 50, 90))
    return float(median), float((high - low) / max(high, 1))


def lighting_group(median, contrast, limits):
    if contrast >= limits["contrast"]:
        return 4
    if median <= limits["dark"]:
        return 1
    if median >= limits["bright"]:
        return 3
    return 2


def background(bev, seen, method, size, median, kernels):
    if method == "closing":
        filled = np.where(seen, bev, median).astype(np.uint8)
        return cv2.morphologyEx(filled, cv2.MORPH_CLOSE, kernels[size])
    # Normalized box mean over warp-valid cells only.
    weights = seen.astype(np.float32)
    total = cv2.boxFilter(bev * weights, -1, (size, size), normalize=False,
                          borderType=cv2.BORDER_CONSTANT)
    count = cv2.boxFilter(weights, -1, (size, size), normalize=False,
                          borderType=cv2.BORDER_CONSTANT)
    return total / np.maximum(count, 1)


def metrics(counts):
    tp, fp, fn = (int(value) for value in counts)
    denominator = 1.25 * tp + fp + 0.25 * fn
    return {
        "tp": tp, "fp": fp, "fn": fn,
        "precision": tp / (tp + fp) if tp + fp else 0.0,
        "recall": tp / (tp + fn) if tp + fn else 0.0,
        "f0_5": 1.25 * tp / denominator if denominator else 0.0,
    }


def evaluate(paths, configs, limits=None):
    counts = np.zeros((len(SCALES), len(configs), len(GROUPS), 3), np.int64)
    timings = np.zeros((len(SCALES), len(configs)), np.int64)
    kernels = {size: np.ones((size, size), np.uint8) for size in (11, 21, 31)}
    groups, orientation = Counter(), Counter()
    lighting = []
    for frame, path in enumerate(paths):
        with np.load(path, allow_pickle=False) as data:
            rgb, classes = data["rgb"], data["classes"]
            valid_gt, target = data["bev_valid"] > 0, data["bev_mask"] > 0
            # USD optical forward is -Z. The camera mount has zero pitch.
            forward = -data["world_from_usd_camera"][:3, 2]
            pitch = math.atan2(forward[2], math.hypot(*forward[:2]))
        if rgb.shape != (480, 640, 3) or valid_gt.shape != (108, 220):
            raise ValueError(f"Unexpected image or grid shape in {path}")
        if target.shape != valid_gt.shape:
            raise ValueError(f"Unexpected target shape in {path}")
        target &= valid_gt
        positives = np.count_nonzero(target)
        start = perf_counter_ns()
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        gray_ns = perf_counter_ns() - start
        # The archive's image semantic mask supplies an independent orientation check.
        projected, semantic_valid = vision.bev_warp(
            (classes == 1).astype(np.uint8) * 255, theta=pitch)
        orientation["pitched_frames"] += abs(pitch) > 1e-8
        projected = (projected > 127) & (semantic_valid > 0)
        for label, mask in (("identity", projected), ("flip_rows", projected[::-1]),
                            ("flip_cols", projected[:, ::-1]), ("flip_both", projected[::-1, ::-1])):
            orientation[label] += np.count_nonzero(mask & target)
        orientation["target_cells"] += positives
        orientation["valid_mask_exact_frames"] += bool(np.array_equal(semantic_valid > 0, valid_gt))

        for scale_index, scale in enumerate(SCALES):
            start = perf_counter_ns()
            bev, valid = warp(gray, scale, pitch)
            warp_ns = perf_counter_ns() - start
            if scale_index == 0:
                stats = brightness(bev, valid)
                lighting.append(stats)
                group = lighting_group(*stats, limits) if limits else 0
                groups[GROUPS[group]] += 1

            start = perf_counter_ns()
            seen = valid > 0
            median = float(np.median(bev[seen]))
            stats_ns = perf_counter_ns() - start
            backgrounds = {}
            masks = {}
            for index, (method, size, ratio, cap, width) in enumerate(configs):
                key = (method, size, ratio, cap)
                if key not in masks:
                    if method == "global":
                        start = perf_counter_ns()
                        threshold = min(cap, ratio * median)
                        base = ((bev < threshold) & seen).astype(np.uint8) * 255
                        mask_ns = stats_ns + perf_counter_ns() - start
                    else:
                        if (method, size) not in backgrounds:
                            start = perf_counter_ns()
                            bg = background(bev, seen, method, size, median, kernels)
                            backgrounds[method, size] = bg, perf_counter_ns() - start
                        bg, bg_ns = backgrounds[method, size]
                        start = perf_counter_ns()
                        base = ((bev < ratio * bg) & seen).astype(np.uint8) * 255
                        mask_ns = bg_ns + perf_counter_ns() - start
                        if method == "closing":
                            mask_ns += stats_ns
                    masks[key] = base, mask_ns

                base, mask_ns = masks[key]
                if configs[index] == BASELINE:
                    start = perf_counter_ns()
                    reference, reference_valid = vision.line_mask(gray, theta=pitch, scale=scale)
                    elapsed = gray_ns + perf_counter_ns() - start
                    if not np.array_equal(base, reference) or not np.array_equal(valid, reference_valid):
                        raise AssertionError(f"Baseline mismatch on {path} at scale {scale}")
                elif width:
                    start = perf_counter_ns()
                    base = vision.remove_wide(base, width)
                    elapsed = gray_ns + warp_ns + mask_ns + perf_counter_ns() - start
                else:
                    elapsed = gray_ns + warp_ns + mask_ns
                timings[scale_index, index] += elapsed

                predicted = (base > 0) & valid_gt
                tp = np.count_nonzero(predicted & target)
                values = (tp, np.count_nonzero(predicted) - tp, positives - tp)
                counts[scale_index, index, 0] += values
                if group:
                    counts[scale_index, index, group] += values
        if (frame + 1) % 100 == 0:
            print(f"{path.parent.parent.name}: {frame + 1}/{len(paths)}", flush=True)

    if orientation["identity"] <= max(orientation[k] for k in ("flip_rows", "flip_cols", "flip_both")):
        raise AssertionError(f"BEV orientation check failed: {orientation}")
    rows = []
    for scale_index, scale in enumerate(SCALES):
        for index, (method, size, ratio, cap, width) in enumerate(configs):
            rows.append({
                "method": method, "kernel": size, "ratio": ratio, "cap": cap,
                "max_width_m": width, "scale": scale,
                "baseline": configs[index] == BASELINE,
                "ms_per_frame": float(timings[scale_index, index] / len(paths) / 1e6),
                "metrics": {name: metrics(counts[scale_index, index, g])
                            for g, name in enumerate(GROUPS) if limits or g == 0},
            })
    return rows, dict(groups), dict(orientation), np.array(lighting)


def rank(row):
    overall = row["metrics"]["overall"]
    return overall["f0_5"], overall["recall"], -row["ms_per_frame"]


def describe(row):
    parts = [f"ratio={row['ratio']:g}"]
    if row["cap"] is not None:
        parts.append(f"cap={row['cap']:g}")
    if row["kernel"]:
        parts.append(f"kernel={row['kernel']}×{row['kernel']}")
    parts.append(f"width={row['max_width_m']:g} m")
    return ", ".join(parts)


def report_row(row, label):
    cells = [label, describe(row), "640×480" if row["scale"] == 1 else "320×240"]
    for group in GROUPS:
        scores = row["metrics"][group]
        cells.append("/".join(f"{scores[key]:.4f}" for key in ("precision", "recall", "f0_5")))
    cells.append(f"{row['ms_per_frame']:.3f}")
    return "| " + " | ".join(cells) + " |"


def port_snippet(row):
    method = row["method"]
    size = row["kernel"]
    lines = [
        f"def tuned_line_mask(gray, theta=0.0, x_max=X_FAR, scale={row['scale']}):",
        "    if scale != 1.0:",
        "        gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)",
        "    bev, valid = bev_warp(gray, theta, x_max, scale)",
        "    seen = valid > 0",
        "    if not seen.any():",
        "        return np.zeros_like(bev), valid",
    ]
    if method == "global":
        lines.append(f"    threshold = min({row['cap']}, {row['ratio']} * float(np.median(bev[seen])))")
    elif method == "closing":
        lines.extend([
            "    median = float(np.median(bev[seen]))",
            "    filled = np.where(seen, bev, median).astype(np.uint8)",
            f"    kernel = np.ones(({size}, {size}), np.uint8)",
            "    background = cv2.morphologyEx(filled, cv2.MORPH_CLOSE, kernel)",
            f"    threshold = {row['ratio']} * background",
        ])
    else:
        lines.extend([
            "    weights = seen.astype(np.float32)",
            f"    kernel = ({size}, {size})",
            "    total = cv2.boxFilter(bev * weights, -1, kernel, normalize=False,",
            "                          borderType=cv2.BORDER_CONSTANT)",
            "    count = cv2.boxFilter(weights, -1, kernel, normalize=False,",
            "                          borderType=cv2.BORDER_CONSTANT)",
            "    background = total / np.maximum(count, 1)",
            f"    threshold = {row['ratio']} * background",
        ])
    lines.append("    line = ((bev < threshold) & seen).astype(np.uint8) * 255")
    if row["max_width_m"]:
        lines.append(f"    line = remove_wide(line, {row['max_width_m']})")
    lines.append("    return line, valid")
    return "\n".join(lines)


def write_report(result):
    rows = result["val"]["candidates"]
    winner = rows[result["winner_index"]]
    floor = result["recall_floor"]
    limits = result["lighting_limits"]
    orientation = result["val"]["orientation"]
    groups = result["val"]["groups"]
    summary_rows = []
    for scale in SCALES:
        baseline = next(r for r in rows if r["scale"] == scale and r["baseline"])
        summary_rows.append(report_row(baseline, "Current rule"))
        for method in ("global", "closing", "box"):
            for filtered in (False, True):
                pool = [r for r in rows if r["scale"] == scale and r["method"] == method
                        and bool(r["max_width_m"]) == filtered]
                eligible = [r for r in pool if r["metrics"]["overall"]["recall"] >= floor]
                best = max(eligible or pool, key=rank)
                label = method + (" + remove_wide" if filtered else "")
                if best is winner:
                    label = "**" + label + " (selected)**"
                if not eligible:
                    label += " (below recall floor)"
                summary_rows.append(report_row(best, label))
    header = "| Candidate | Parameters | Input | Overall P/R/F0.5 | Dark | Normal | Bright | High-contrast shadow | ms/frame |"
    separator = "|---|---|---|---|---|---|---|---|---:|"
    resolution = "640×480" if winner["scale"] == 1.0 else "320×240"
    report = f"""# Near BEV rule tuning on Isaac

Selected **{winner['method']} at {resolution}** with {describe(winner)}. The validation recall floor was **{floor:.6f}**, set by subtracting 0.02 from the current rule at 640×480. Selection maximized pooled validation F0.5 among candidates meeting that floor.

## Validation results

Each metric cell reports pooled precision / recall / F0.5. Each method row shows the best eligible run in that resolution and width-filter category. Where a category had no eligible run, the row shows its highest-F0.5 run. The complete train and validation sweep, raw TP/FP/FN counts, and frame manifests are in [results.json](results.json).

{header}
{separator}
{chr(10).join(summary_rows)}

## Protocol

- Drew 200 eligible training maps and five frames per map with seed {result['seed']['train']}. Evaluated all 50 validation maps with ten frames per map sampled with seed {result['seed']['val']}. Sampling was without replacement over sorted paths. Training had 1,000 frames and validation had 500.
- Evaluated {len(rows)} configurations across both scales. Global ratios were 0.48, 0.55, 0.62, 0.69 and 0.76, with caps 105, 125, 145 and 255. Local ratios were 0.55, 0.65, 0.75, 0.85 and 0.92 with square kernels of 11, 21 and 31 cells. Crossed each with width cutoffs of 0, 0.03, 0.05 and 0.08 m, using the repository's `remove_wide`. Closing fills warp-invalid cells with the valid-cell median before filtering. The box mean uses warp-valid neighbors only. The optional histogram predictor was skipped.
- Scored all cells inside archived `bev_valid`, including false negatives where a ground-truth line fell outside the prediction's warp validity. Both resolutions use x_max=0.85 m and the same nose-up pitch recovered from the archived camera transform (the elevation of USD optical forward, −Z). Validation included {orientation['pitched_frames']} nonzero-pitch frames. Frames without line pixels still contribute false positives. Pooled counts define F0.5 as 1.25 TP / (1.25 TP + FP + 0.25 FN).
- BEV rows run from far to near and columns from robot left to right. Validation semantic-class projection overlapped {orientation['identity']:,} target cells in native orientation, versus {orientation['flip_rows']:,} with rows flipped, {orientation['flip_cols']:,} with columns flipped and {orientation['flip_both']:,} with both flipped. The full-resolution warp-valid mask matched the archived mask on {orientation['valid_mask_exact_frames']}/500 validation frames.
- The baseline was bit-identical to `vision.line_mask` for the line and validity masks at both scales on all 1,500 frames.
- Lighting groups use percentiles of the full-resolution grayscale BEV over warp-valid cells. Assign high-contrast shadow first when (P90−P10)/max(P90,1) ≥ {limits['contrast']:.6f}, the training 75th percentile. Otherwise assign dark when P50 ≤ {limits['dark']:g}, the training 25th percentile, and bright when P50 ≥ {limits['bright']:g}, the training 75th percentile. Remaining frames are normal. The shadow group is an intensity-based proxy. Validation counts were {groups.get('dark', 0)} dark, {groups.get('normal', 0)} normal, {groups.get('bright', 0)} bright and {groups.get('high-contrast-shadow', 0)} high-contrast shadow.
- Time is the mean over 500 validation frames on {result['cpu']}, with one CPU process and one OpenCV thread. The baseline times the original function plus grayscale conversion. Candidate times sum measured grayscale, resize/warp, thresholding and any background or width filtering. Disk I/O and scoring are excluded. The 320×240 path includes downsampling from the archived 640×480 input, as in the current rule. Peak process RSS was {result['peak_rss_mib']:.1f} MiB.
- Validation was used for rule selection. These results measure offline BEV segmentation on the sampled Isaac frames.

## Port into vision.py

The function accepts the same full-size grayscale input and returns the existing 0/255 line and validity masks. Use the selected scale in the caller if it passes a scale explicitly. Apply any selected width filter only once.

```python
{port_snippet(winner)}
```

Run this sweep with a Python environment containing NumPy and OpenCV.

```bash
python -B experiments/rule_tune/tune_rule.py
```
"""
    (HERE / "REPORT.md").write_text(report)


def main():
    train = sample("train", 200, 5, 1729)
    val = sample("val", 50, 10, 1730)
    configs = list(configurations())
    train_rows, _, train_orientation, stats = evaluate(train, configs)
    limits = dict(zip(("dark", "bright"), np.percentile(stats[:, 0], (25, 75)).tolist()))
    limits["contrast"] = float(np.percentile(stats[:, 1], 75))
    val_rows, groups, val_orientation, _ = evaluate(val, configs, limits)
    baseline = next(r for r in val_rows if r["scale"] == 1.0 and r["baseline"])
    recall_floor = baseline["metrics"]["overall"]["recall"] - 0.02
    winner_index = max((i for i, r in enumerate(val_rows)
                        if r["metrics"]["overall"]["recall"] >= recall_floor),
                       key=lambda i: rank(val_rows[i]))
    cpu = next(line.split(":", 1)[1].strip() for line in Path("/proc/cpuinfo").read_text().splitlines()
               if line.startswith("model name"))
    result = {
        "seed": {"train": 1729, "val": 1730},
        "vision_sha256": hashlib.sha256(VISION.read_bytes()).hexdigest(),
        "opencv": cv2.__version__, "numpy": np.__version__, "cpu": cpu,
        "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
        "baseline_bit_exact_pairs": (len(train) + len(val)) * len(SCALES),
        "lighting_limits": limits, "recall_floor": recall_floor, "winner_index": winner_index,
        "train": {"candidates": train_rows, "orientation": train_orientation,
                  "frames": [str(p.relative_to(HERE / "data")) for p in train]},
        "val": {"candidates": val_rows, "orientation": val_orientation,
                "frames": [str(p.relative_to(HERE / "data")) for p in val], "groups": groups},
    }
    (HERE / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    write_report(result)
    print("Selected:", describe(val_rows[winner_index]), val_rows[winner_index]["metrics"]["overall"])


if __name__ == "__main__":
    main()
