#!/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
"""Extract & cache BEV keyframes + verified multi-view GT masks for all 24 stratified real bags."""
import concurrent.futures
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))
import gt_builder as gb  # noqa: E402

BAG_ROOT = Path("/media/rvlab/외장/bag")
CACHE_DIR = THIS_DIR / "cache"

# Locked stratified split (ZERO bag overlap across Train / Val / Holdout Test; V3_03 excluded due to odom jump)
SPLITS = {
    "train": [
        "p5_pp7_01", "p5_pp7_02", "p5_pp7_04",
        "V3_01", "V3_07",
        "V2_01", "V2_03",
        "ssd_02", "ssd_04", "ssd_09", "ssd_11", "ssd_13",
    ],
    "val": [
        "p5_pp7_03", "p5_pp7_05",
        "V3_06",
        "V2_02",
        "ssd_03", "ssd_12",
    ],
    "test": [
        "p5_pp7_06",
        "V3_08",
        "V2_04",
        "ssd_07", "ssd_10", "ssd_15",
    ],
}


def process_one_bag(bag_name: str):
    cv2.setNumThreads(1)
    t0 = time.perf_counter()
    bag_dir = BAG_ROOT / bag_name
    mcaps = sorted(bag_dir.glob("*.mcap"))
    if not mcaps:
        raise FileNotFoundError(f"No .mcap in {bag_dir}")
    out_npz = CACHE_DIR / f"{bag_name}.npz"
    if out_npz.exists():
        d = np.load(out_npz)
        gts = d["gt"]
        K = len(gts)
        stats = {
            "bag": bag_name,
            "stream_frames": -1,
            "keyframes": K,
            "pos_frames": int((gts.reshape(K, -1).sum(axis=1) > 0).sum()),
            "gt_px": int((gts > 0).sum()),
            "ign_px": int((d["ignore"] > 0).sum()),
            "mean_views": float(d["n_views"].mean()),
            "glare_frames": int(d["is_glare"].sum()),
            "dark_frames": int(d["is_dark"].sum()),
            "offboard_frames": int(d["has_offboard"].sum()),
            "elapsed_s": 0.0,
            "size_mb": round(out_npz.stat().st_size / 1e6, 2),
        }
        print(f"[CACHED] {bag_name:10s} kfs={K:3d} gt_px={stats['gt_px']:6d}", flush=True)
        return stats

    stream = gb.load_bag_stream(mcaps[0], step_dist_m=0.04, step_yaw_deg=4.5)
    gb.precompute_stream_cues(stream)
    kfs = gb.select_keyframe_indices(stream["poses"], step_dist_m=0.18, step_yaw_deg=20.0)

    valid = stream["valid"]
    seen = valid > 0
    K = len(kfs)
    H, W = valid.shape

    bevs = np.empty((K, H, W, 3), dtype=np.uint8)
    grays = np.empty((K, H, W), dtype=np.uint8)
    gts = np.empty((K, H, W), dtype=np.uint8)
    ignores = np.empty((K, H, W), dtype=np.uint8)
    boards = np.empty((K, H, W), dtype=np.uint8)
    min_dists = np.empty((K, H, W), dtype=np.float16)
    poses = np.empty((K, 4), dtype=np.float64)
    frame_ids = np.empty((K,), dtype=np.int32)
    n_views = np.empty((K,), dtype=np.int16)
    is_glare = np.zeros((K,), dtype=bool)
    is_dark = np.zeros((K,), dtype=bool)
    has_offboard = np.zeros((K,), dtype=bool)

    for j, kf in enumerate(kfs):
        res = gb.build_keyframe_gt(stream, kf)
        bev = stream["bevs"][kf]
        gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
        bevs[j] = bev
        grays[j] = gray
        gts[j] = res["gt"]
        ignores[j] = res["ignore"]
        boards[j] = res["board"]
        min_dists[j] = res["min_dist"].astype(np.float16)
        poses[j] = stream["poses"][kf]
        frame_ids[j] = stream["frame_ids"][kf]
        n_views[j] = res["n_views"]

        # Scene attributes for granular error breakdown
        bmask = res["board"] > 0
        if bmask.any():
            g_b = gray[bmask]
            is_glare[j] = bool((g_b >= 218).mean() >= 0.03)
            is_dark[j] = bool(float(np.median(g_b)) <= 155.0)
        has_offboard[j] = bool((seen & (~bmask)).mean() >= 0.08)

    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out_npz,
        bevs=bevs,
        grays=grays,
        valid=valid,
        r0=np.int32(stream["r0"]),
        gt=gts,
        ignore=ignores,
        board=boards,
        min_dist=min_dists,
        poses=poses,
        frame_ids=frame_ids,
        n_views=n_views,
        is_glare=is_glare,
        is_dark=is_dark,
        has_offboard=has_offboard,
    )

    dt = time.perf_counter() - t0
    gt_px = int((gts > 0).sum())
    ign_px = int((ignores > 0).sum())
    pos_frames = int((gts.reshape(K, -1).sum(axis=1) > 0).sum())
    stats = {
        "bag": bag_name,
        "stream_frames": len(stream["bevs"]),
        "keyframes": K,
        "pos_frames": pos_frames,
        "gt_px": gt_px,
        "ign_px": ign_px,
        "mean_views": float(n_views.mean()),
        "glare_frames": int(is_glare.sum()),
        "dark_frames": int(is_dark.sum()),
        "offboard_frames": int(has_offboard.sum()),
        "elapsed_s": round(dt, 1),
        "size_mb": round(out_npz.stat().st_size / 1e6, 2),
    }
    print(
        f"[OK] {bag_name:10s} kfs={K:3d} (pos={pos_frames:3d} glare={stats['glare_frames']:2d} "
        f"dark={stats['dark_frames']:2d} offb={stats['offboard_frames']:2d}) "
        f"views={stats['mean_views']:4.1f} gt_px={gt_px:6d} {dt:5.1f}s ({stats['size_mb']:.1f} MB)",
        flush=True,
    )
    return stats


def main():
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    all_bags = SPLITS["train"] + SPLITS["val"] + SPLITS["test"]
    t_all = time.perf_counter()
    results = []
    # 8 workers utilizes 16-core CPU for ECC alignment while keeping USB read bounded
    with concurrent.futures.ProcessPoolExecutor(max_workers=8) as ex:
        futs = {ex.submit(process_one_bag, b): b for b in all_bags}
        for fut in concurrent.futures.as_completed(futs):
            results.append(fut.result())

    results.sort(key=lambda r: r["bag"])
    manifest = {
        "splits": SPLITS,
        "bags": {r["bag"]: r for r in results},
        "total_elapsed_s": round(time.perf_counter() - t_all, 1),
    }
    for sp, names in SPLITS.items():
        kfs = sum(manifest["bags"][n]["keyframes"] for n in names)
        gt_px = sum(manifest["bags"][n]["gt_px"] for n in names)
        print(f"SPLIT {sp:5s}: {len(names):2d} bags, {kfs:4d} keyframes, {gt_px:8d} GT pixels")
    (CACHE_DIR / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"Done in {manifest['total_elapsed_s']}s -> {CACHE_DIR / 'manifest.json'}")


if __name__ == "__main__":
    main()
