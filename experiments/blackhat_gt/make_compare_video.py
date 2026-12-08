#!/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
"""Render side-by-side comparison video:
  LEFT  : Baseline (bh_min=30.0, bh_rel=0.25, map_miss_confirm=0, x_far_flat=1.10m)
  RIGHT : Tuned + Anti-Erasure + 1.3m (bh_min=36.0, bh_rel=0.18, map_miss_confirm=4, x_far_flat=1.30m)

Layout (1760 x 880, 30 fps at 2x speed, LineMap updated at full 30 Hz):
  Top bar:    Bag name, time, travel distance, color legend
  Top row:    [Left: Baseline BEV 1.1m]  [Center: Real Camera (Yellow=1.1m, Cyan=1.3m)]  [Right: Tuned BEV 1.3m]
  Bottom row: [Bottom-Left: Baseline LineMap live + erased count]  [Bottom-Right: Tuned+NoErase+1.3m LineMap live]
"""
import argparse
import math
import os
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from mcap.reader import make_reader

REPO_ROOT = Path(__file__).resolve().parents[2]
P5_FIX_PKG = Path("/home/rvlab/lf_batches/p5_pp7_fix/src/line_follower")
PKG_DIR = P5_FIX_PKG if P5_FIX_PKG.exists() else (REPO_ROOT / "src/line_follower")

CALIB_PATH = PKG_DIR / "config/calib_real_1205.yaml"
if CALIB_PATH.exists():
    os.environ["LF_CAMERA_CALIB"] = str(CALIB_PATH)
os.environ["LF_X_NEAR"] = "0.350"
os.environ["LF_X_FAR"] = "1.30"
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from line_follower import line_map as lm_mod  # noqa: E402
from line_follower import vision  # noqa: E402
from line_follower.line_map import LineMap  # noqa: E402
from line_follower.perception import board  # noqa: E402

THIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))
import gt_builder as gb  # noqa: E402

BASE_PITCH_RAD = math.radians(0.33) + vision.MOUNT_PITCH
IMAGE_DELAY_S = 0.03
_E1 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def find_ffmpeg():
    for cand in [
        shutil.which("ffmpeg"),
        "/home/rvlab/miniforge3/envs/caddreamer/bin/ffmpeg",
    ]:
        if cand and Path(cand).exists():
            try:
                r = subprocess.run([str(cand), "-version"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                if r.returncode == 0:
                    return str(cand)
            except Exception:
                pass
    return None


def lm_world_to_rc(x: float, y: float):
    return int(round(y / lm_mod.RES)) + lm_mod.C0, int(round(x / lm_mod.RES)) + lm_mod.C0


def draw_bev_panel(bev_bgr, valid, r0, fin_mask, diff_gain=None, diff_lost=None, raw_drop=None,
                   title="", subtitle="", out_w=620, out_h=356):
    vis = bev_bgr.copy()
    h, w = vis.shape[:2]

    for dm in (0.4, 0.6, 0.8, 1.0, 1.2):
        row = int(round((vision.X_FAR - dm) / vision.RES)) - r0
        if 0 <= row < h:
            col_l = (110, 110, 45) if dm >= 1.1 else (75, 75, 75)
            cv2.line(vis, (0, row), (w - 1, row), col_l, 1)
    cx = int(round(vision.Y_HALF / vision.RES))
    if 0 <= cx < w:
        cv2.line(vis, (cx, 0), (cx, h - 1), (65, 65, 65), 1)

    if raw_drop is not None:
        vis[raw_drop] = (45, 45, 165)
    if diff_gain is not None:
        both = (fin_mask > 0) & (~diff_gain)
        vis[both] = (0, 235, 0)
        vis[diff_gain] = (255, 255, 0)
        if diff_lost is not None:
            vis[diff_lost] = (0, 110, 255)
    else:
        vis[fin_mask > 0] = (0, 235, 0)

    cnts, _ = cv2.findContours((valid > 0).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(vis, cnts, -1, (180, 150, 40), 1)

    body_h = out_h - 46
    scale = min(out_w / w, body_h / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(vis, (nw, nh), interpolation=cv2.INTER_NEAREST)

    for dm in (0.4, 0.6, 0.8, 1.0, 1.2):
        row = int(round((vision.X_FAR - dm) / vision.RES)) - r0
        ry = int(round(row * scale))
        if 12 <= ry < nh - 2:
            col_t = (255, 255, 100) if dm >= 1.1 else (235, 235, 235)
            cv2.putText(resized, f"{dm:.1f}m", (6, ry - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.43, col_t, 1, cv2.LINE_AA)

    panel = np.full((out_h, out_w, 3), 24, dtype=np.uint8)
    cv2.rectangle(panel, (0, 0), (out_w, 44), (38, 38, 44), -1)
    cv2.putText(panel, title, (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(panel, subtitle, (10, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 230, 255), 1, cv2.LINE_AA)

    x0 = (out_w - nw) // 2
    y0 = 46 + (body_h - nh) // 2
    panel[y0 : y0 + nh, x0 : x0 + nw] = resized
    return panel


def draw_camera_panel(und_bgr, trap_11, trap_13, out_w=500, out_h=356):
    vis = und_bgr.copy()
    pts13 = np.array(trap_13, dtype=np.int32).reshape(-1, 1, 2)
    pts11 = np.array(trap_11, dtype=np.int32).reshape(-1, 1, 2)
    cv2.polylines(vis, [pts13], isClosed=True, color=(255, 255, 0), thickness=2, lineType=cv2.LINE_AA)
    cv2.polylines(vis, [pts11], isClosed=True, color=(0, 210, 255), thickness=2, lineType=cv2.LINE_AA)

    body_h = out_h - 46
    h, w = vis.shape[:2]
    scale = min(out_w / w, body_h / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(vis, (nw, nh), interpolation=cv2.INTER_AREA)

    panel = np.full((out_h, out_w, 3), 24, dtype=np.uint8)
    cv2.rectangle(panel, (0, 0), (out_w, 44), (38, 38, 44), -1)
    cv2.putText(panel, "Real Camera (/camera/image_raw)", (10, 19),
                cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(panel, "Yellow = 1.10m (old)  |  Cyan = 1.30m (new)", (10, 38),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 240, 255), 1, cv2.LINE_AA)
    x0 = (out_w - nw) // 2
    y0 = 46 + (body_h - nh) // 2
    panel[y0 : y0 + nh, x0 : x0 + nw] = resized
    return panel


def draw_linemap_panel(lm: LineMap, pose, bbox, ref_grid=None, erased_flash=None,
                       title="", subtitle="", out_w=870, out_h=468):
    r_min, r_max, c_min, c_max = bbox
    seen = lm.seen[r_min:r_max, c_min:c_max] > 0
    grid = lm.grid[r_min:r_max, c_min:c_max] > 0
    h, w = seen.shape

    # Distinct slate-blue background for UNSEEN (never confused with black mapped line!)
    canvas = np.full((h, w, 3), (62, 54, 46), dtype=np.uint8)
    canvas[seen] = (212, 204, 190)

    if ref_grid is not None:
        rg = ref_grid[r_min:r_max, c_min:c_max] > 0
        both = grid & rg
        gained = grid & (~rg)
        canvas[both] = (15, 15, 15)
        canvas[gained] = (255, 220, 0)  # bright cyan: recovered / protected line!
    else:
        canvas[grid] = (15, 15, 15)
        if erased_flash is not None:
            ef = erased_flash[r_min:r_max, c_min:c_max]
            if ef.any():
                # Show recently erased gaps in RED on Baseline map!
                canvas[ef & (~grid)] = (0, 30, 240)

    x, y, yaw = pose
    pr, pc = lm_world_to_rc(x, y)
    pr -= r_min
    pc -= c_min
    if 0 <= pr < h and 0 <= pc < w:
        pr2, pc2 = lm_world_to_rc(x + 0.24 * math.cos(yaw), y + 0.24 * math.sin(yaw))
        pr2 -= r_min
        pc2 -= c_min
        cv2.circle(canvas, (pc, pr), 10, (0, 60, 255), -1)
        cv2.arrowedLine(canvas, (pc, pr), (pc2, pr2), (0, 230, 255), 4, tipLength=0.35)

    body_h = out_h - 46
    scale = min((out_w - 12) / w, (body_h - 8) / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(canvas, (nw, nh), interpolation=cv2.INTER_AREA)

    panel = np.full((out_h, out_w, 3), 24, dtype=np.uint8)
    cv2.rectangle(panel, (0, 0), (out_w, 44), (38, 38, 44), -1)
    cv2.putText(panel, title, (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(panel, subtitle, (10, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (180, 230, 255), 1, cv2.LINE_AA)

    x0 = (out_w - nw) // 2
    y0 = 46 + (body_h - nh) // 2
    panel[y0 : y0 + nh, x0 : x0 + nw] = resized
    return panel


def run_perception_one(und_bgr, x_far, bh_min, bh_rel, ef=0):
    bev, valid, r0 = vision.bev_roi(und_bgr, BASE_PITCH_RAD, x_far, scale=1.0)
    gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
    raw = vision.blackhat_bev(gray, valid, kernel=9, min_diff=bh_min, rel=bh_rel, kernel2=0, edge_fill=ef)
    thin = vision.remove_thin(raw, 3)
    comp, labels = board.component_filter_fast(thin, return_labels=True)
    fin = board.board_filter_fast(comp, bev, valid, margin_cm=2.5, min_inside=0.25, labels=labels)
    v_out = board.mask_dropped_edge(thin, fin, valid, bev_bgr=bev, labels=labels)
    raw_drop = (raw > 0) & (fin == 0)
    return bev, valid, r0, fin, v_out, raw_drop


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", default="/media/rvlab/외장/bag/p5_pp7_06/p5_pp7_06_0.mcap")
    ap.add_argument("--out", default=str(THIS_DIR / "results/compare_p5_pp7_06_full_upgrade.mp4"))
    ap.add_argument("--skip", type=int, default=2)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--miss-confirm", type=int, default=4)
    ap.add_argument("--xfar-new", type=float, default=1.30)
    args = ap.parse_args()

    t_start = time.perf_counter()
    bag_path = Path(args.bag)
    out_mp4 = Path(args.out)
    out_mp4.parent.mkdir(parents=True, exist_ok=True)

    poses_raw = []
    with open(bag_path, "rb") as f:
        for _, _, msg in make_reader(f).iter_messages(topics=["/lf/pose"]):
            poses_raw.append(gb.decode_lf_pose(msg.data))
    p_arr = np.asarray(poses_raw, dtype=np.float64)
    p_arr = p_arr[np.argsort(p_arr[:, 0])]
    t_p, x_p, y_p = p_arr[:, 0], p_arr[:, 1], p_arr[:, 2]
    yaw_p = np.unwrap(p_arr[:, 3])
    tr_p = p_arr[:, 4]

    mov_idx = int(np.argmax((tr_p - tr_p[0]) > 0.02))
    t_move_start = max(t_p[0], t_p[mov_idx] - 1.0)

    pts_rc = [lm_world_to_rc(float(x), float(y)) for x, y in zip(x_p[::10], y_p[::10])]
    rs = [p[0] for p in pts_rc]
    cs = [p[1] for p in pts_rc]
    pad_c = int(round(1.45 / lm_mod.RES))
    bbox = (
        max(0, min(rs) - pad_c),
        min(lm_mod.SIZE, max(rs) + pad_c),
        max(0, min(cs) - pad_c),
        min(lm_mod.SIZE, max(cs) + pad_c),
    )

    def _trap(xf):
        out = []
        for gx, gy in [(xf, vision.Y_HALF), (xf, -vision.Y_HALF),
                       (vision.X_NEAR, -vision.Y_HALF), (vision.X_NEAR, vision.Y_HALF)]:
            u, v = vision.ground_to_image(gx, gy, BASE_PITCH_RAD)
            out.append([int(round(u)), int(round(v))])
        return out

    trap_11 = _trap(1.10)
    trap_13 = _trap(args.xfar_new)

    OUT_W, OUT_H = 1760, 880
    ffmpeg_bin = find_ffmpeg()
    ff_proc = None
    cv_writer = None
    if ffmpeg_bin:
        cmd = [
            ffmpeg_bin, "-y", "-hide_banner", "-loglevel", "error",
            "-f", "rawvideo", "-vcodec", "rawvideo",
            "-pix_fmt", "bgr24", "-s", f"{OUT_W}x{OUT_H}", "-r", str(args.fps),
            "-i", "-",
            "-c:v", "libx264", "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart",
            str(out_mp4),
        ]
        ff_proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    else:
        cv_writer = cv2.VideoWriter(str(out_mp4), cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (OUT_W, OUT_H))

    lm_base = LineMap(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_miss_confirm=0, map_far_cone="22,0.6")
    lm_new = LineMap(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_miss_confirm=args.miss_confirm, map_far_cone="22,0.6")
    full_lb = np.zeros((vision.BH, vision.BW), np.uint8)
    full_vb = np.zeros((vision.BH, vision.BW), np.uint8)
    full_ln = np.zeros((vision.BH, vision.BW), np.uint8)
    full_vn = np.zeros((vision.BH, vision.BW), np.uint8)

    # Track real gap-erasure counts & decay flash on Baseline so erasures pop visually in RED!
    wiped_b_total = 0
    wiped_n_total = 0
    erased_flash_b = np.zeros((lm_mod.SIZE, lm_mod.SIZE), dtype=np.uint8)

    processed = 0
    written = 0
    preview_saved = False
    C0, RES, SIZE = lm_mod.C0, lm_mod.RES, lm_mod.SIZE

    with open(bag_path, "rb") as f:
        for _, _, msg in make_reader(f).iter_messages(topics=["/camera/image_raw"]):
            sec, nsec = struct.unpack_from("<iI", msg.data, 4)
            ts = sec + nsec * 1e-9 - IMAGE_DELAY_S
            if ts < t_move_start or ts > t_p[-1]:
                continue
            xi = float(np.interp(ts, t_p, x_p))
            yi = float(np.interp(ts, t_p, y_p))
            yawi = float(np.interp(ts, t_p, yaw_p))
            tri = float(np.interp(ts, t_p, tr_p)) - float(tr_p[0])

            bgr, _ = gb.decode_ros_image(msg.data)
            und = vision.undistort(bgr)

            bev_b, val_b, r0_b, fin_b, vout_b, drop_b = run_perception_one(und, 1.10, 30.0, 0.25, 0)
            bev_n, val_n, r0_n, fin_n, vout_n, drop_n = run_perception_one(und, args.xfar_new, 36.0, 0.18, 0)

            full_lb.fill(0); full_vb.fill(0)
            full_lb[r0_b:] = fin_b; full_vb[r0_b:] = vout_b
            full_ln.fill(0); full_vn.fill(0)
            full_ln[r0_n:] = fin_n; full_vn[r0_n:] = vout_n

            # Local patch snapshot to count gap erasures
            ci0 = max(0, int(round(yi / RES)) + C0 - 290)
            ci1 = min(SIZE, ci0 + 580)
            cj0 = max(0, int(round(xi / RES)) + C0 - 290)
            cj1 = min(SIZE, cj0 + 580)
            pb_sub = lm_base.grid[ci0:ci1, cj0:cj1].copy()
            pn_sub = lm_new.grid[ci0:ci1, cj0:cj1].copy()

            lm_base.update(full_lb, full_vb, (xi, yi, yawi))
            lm_new.update(full_ln, full_vn, (xi, yi, yawi))

            eb = (pb_sub > 0) & (lm_base.grid[ci0:ci1, cj0:cj1] == 0)
            if eb.any():
                surv_b = cv2.dilate((lm_base.grid[ci0:ci1, cj0:cj1] > 0).astype(np.uint8), _E1) > 0
                wb = eb & (~surv_b)
                wiped_b_total += int(wb.sum())
                erased_flash_b[ci0:ci1, cj0:cj1][wb] = 45
            en = (pn_sub > 0) & (lm_new.grid[ci0:ci1, cj0:cj1] == 0)
            if en.any():
                surv_n = cv2.dilate((lm_new.grid[ci0:ci1, cj0:cj1] > 0).astype(np.uint8), _E1) > 0
                wiped_n_total += int((en & (~surv_n)).sum())

            np.maximum(erased_flash_b, 1, out=erased_flash_b, where=erased_flash_b > 0)
            erased_flash_b[erased_flash_b > 0] -= 1

            processed += 1
            if (processed - 1) % args.skip != 0:
                continue

            # Compare BEV masks in common full-BEV coordinates so Cyan shows BOTH better detection & 1.1-1.3m gain!
            b_in_n = full_lb[r0_n:] > 0
            n_pos = fin_n > 0
            gained = n_pos & (~b_in_n)
            lost = b_in_n & (~n_pos)

            p_left = draw_bev_panel(
                bev_b, val_b, r0_b, fin_b, raw_drop=drop_b,
                title="LEFT: Baseline (30, 0.25 | mc=0 | x_far=1.10m)",
                subtitle=f"det={int((fin_b>0).sum()):4d} px | Green=det  Red=dropped",
                out_w=620, out_h=356,
            )
            p_mid = draw_camera_panel(und, trap_11, trap_13, out_w=500, out_h=356)
            p_right = draw_bev_panel(
                bev_n, val_n, r0_n, fin_n, diff_gain=gained, diff_lost=lost,
                title=f"RIGHT: Tuned+NoErase+Far (36, 0.18 | mc={args.miss_confirm} | x_far={args.xfar_new:.2f}m)",
                subtitle=f"det={int(n_pos.sum()):4d} px | CYAN=+{int(gained.sum())} newly detected (incl. 1.1-1.3m!)",
                out_w=620, out_h=356,
            )

            mb_cells = int((lm_base.grid > 0).sum())
            mn_cells = int((lm_new.grid > 0).sum())
            mg_cells = int(((lm_new.grid > 0) & (lm_base.grid == 0)).sum())

            m_left = draw_linemap_panel(
                lm_base, (xi, yi, yawi), bbox, ref_grid=None, erased_flash=(erased_flash_b > 0),
                title="Baseline LineMap (miss_confirm=0, x_far=1.10m)",
                subtitle=f"cells={mb_cells:5d} | gap-wiped={wiped_b_total:5d}c (RED flash = erased line!)",
                out_w=870, out_h=468,
            )
            m_right = draw_linemap_panel(
                lm_new, (xi, yi, yawi), bbox, ref_grid=lm_base.grid,
                title=f"Upgraded LineMap (miss_confirm={args.miss_confirm}, x_far={args.xfar_new:.2f}m)",
                subtitle=f"cells={mn_cells:5d} | gap-wiped={wiped_n_total:4d}c | CYAN=+{mg_cells} protected/far cells",
                out_w=870, out_h=468,
            )

            frame = np.full((OUT_H, OUT_W, 3), 16, dtype=np.uint8)
            cv2.rectangle(frame, (0, 0), (OUT_W, 42), (28, 32, 42), -1)
            rel_t = ts - t_move_start
            hdr = (
                f"{bag_path.parent.name} ({args.skip}x)  |  t={rel_t:5.1f}s  travel={tri:5.2f}m  |  "
                f"RED flash (Left) = erased line  |  CYAN (Right) = newly recovered / protected / 1.3m lookahead"
            )
            cv2.putText(frame, hdr, (14, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (240, 245, 255), 1, cv2.LINE_AA)
            frame[46 : 46 + 356, 6 : 6 + 620] = p_left
            frame[46 : 46 + 356, 630 : 630 + 500] = p_mid
            frame[46 : 46 + 356, 1134 : 1134 + 620] = p_right
            frame[408 : 408 + 468, 6 : 6 + 870] = m_left
            frame[408 : 408 + 468, 884 : 884 + 870] = m_right

            if ff_proc is not None:
                ff_proc.stdin.write(frame.tobytes())
            else:
                cv_writer.write(frame)
            written += 1

            if not preview_saved and tri >= 7.5:
                prev_path = out_mp4.with_suffix(".preview.png")
                cv2.imwrite(str(prev_path), frame)
                preview_saved = True

    if ff_proc is not None:
        ff_proc.stdin.close()
        if ff_proc.wait() != 0:
            raise RuntimeError("ffmpeg failed")
    else:
        cv_writer.release()

    print(f"DONE! {out_mp4} ({written} frames, {written/args.fps:.1f}s, {out_mp4.stat().st_size/1e6:.1f} MB) "
          f"wiped: base={wiped_b_total} vs new={wiped_n_total} in {time.perf_counter()-t_start:.1f}s", flush=True)


if __name__ == "__main__":
    main()
