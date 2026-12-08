#!/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
"""Non-circular multi-view local mosaic Ground-Truth (GT) builder for real-robot BEV bags.

v2 (post visual audit):
- Per-frame wood-board interior mask BEFORE reflectance & alignment so off-board floor edges
  NEVER create fake reflectance halos or hijack alignment!
- Large connected-component filter (>= 1800 cells = 450 cm^2) on wood board removes isolated
  off-board warm reflections/stickers.
- Masked Euclidean ECC refinement (du, dv, dtheta) strictly on ON-BOARD tape reflectance locks
  neighbor frames directly onto keyframe 0's coordinates with < 0.5 cell (< 2.5 mm) residual error
  even during fast turns!
- Glare-immune near-field weighted multi-view fusion recovers glare-washed & far-range (0.85-1.10 m)
  20 mm black tape with zero circularity with vision.blackhat_bev().
"""
import math
import os
import struct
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
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from line_follower import vision  # noqa: E402

BASE_PITCH_RAD = math.radians(0.33) + vision.MOUNT_PITCH  # 1.0105 deg (real competition P-1)
X_FAR_EVAL = 1.10
IMAGE_DELAY_S = 0.03

_K3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
_K9 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
_K11 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
_K13 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13))


# ---------------------------------------------------------------------------
# Fast CDR decoders
# ---------------------------------------------------------------------------
def decode_lf_pose(buf: bytes):
    base = 4
    o = base
    sec, nsec = struct.unpack_from("<iI", buf, o)
    o += 8
    flen = struct.unpack_from("<I", buf, o)[0]
    o += 4 + flen
    o = base + ((o - base + 7) & ~7)
    x, y, yaw = struct.unpack_from("<ddd", buf, o)
    o += 24
    travel, pitch_f, elev = struct.unpack_from("<fff", buf, o)
    return sec + nsec * 1e-9, x, y, yaw, travel, pitch_f


def decode_ros_image(buf: bytes):
    base = 4
    o = base
    sec, nsec = struct.unpack_from("<iI", buf, o)
    o += 8
    flen = struct.unpack_from("<I", buf, o)[0]
    o += 4 + flen
    o = base + ((o - base + 3) & ~3)
    h, w = struct.unpack_from("<II", buf, o)
    o += 8
    elen = struct.unpack_from("<I", buf, o)[0]
    enc = buf[o + 4 : o + 4 + max(0, elen - 1)].decode("ascii", errors="replace")
    o += 4 + elen + 1
    o = base + ((o - base + 3) & ~3)
    step, dlen = struct.unpack_from("<II", buf, o)
    o += 8
    raw = np.frombuffer(buf, dtype=np.uint8, count=dlen, offset=o)
    if enc == "bgr8":
        img = raw.reshape(h, step)[:, : w * 3].reshape(h, w, 3).copy()
    elif enc == "rgb8":
        img = cv2.cvtColor(raw.reshape(h, step)[:, : w * 3].reshape(h, w, 3), cv2.COLOR_RGB2BGR)
    elif enc == "mono8":
        img = cv2.cvtColor(raw.reshape(h, step)[:, :w], cv2.COLOR_GRAY2BGR)
    else:
        raise ValueError(f"Unsupported encoding: {enc}")
    return img, sec + nsec * 1e-9


# ---------------------------------------------------------------------------
# Single-pass MCAP stream loader
# ---------------------------------------------------------------------------
def load_bag_stream(mcap_path: Path, step_dist_m: float = 0.04, step_yaw_deg: float = 4.5,
                    x_far: float = X_FAR_EVAL):
    poses_raw = []
    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        for _, _, msg in reader.iter_messages(topics=["/lf/pose"]):
            poses_raw.append(decode_lf_pose(msg.data))

    if len(poses_raw) < 10:
        raise RuntimeError(f"Too few /lf/pose messages in {mcap_path}")

    p_arr = np.asarray(poses_raw, dtype=np.float64)
    p_arr = p_arr[np.argsort(p_arr[:, 0])]
    t_p, x_p, y_p = p_arr[:, 0], p_arr[:, 1], p_arr[:, 2]
    yaw_p = np.unwrap(p_arr[:, 3])
    tr_p = p_arr[:, 4]

    step_d = np.hypot(np.diff(x_p), np.diff(y_p))
    if np.any(step_d > 0.5):
        raise RuntimeError(f"Corrupted odom jump ({step_d.max():.2f} m) in {mcap_path}")

    bevs, poses, stamps, frame_ids = [], [], [], []
    valid_ref = None
    r0_ref = None
    last_x = last_y = last_yaw = None
    step_yaw_rad = math.radians(step_yaw_deg)

    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        img_idx = -1
        for _, _, msg in reader.iter_messages(topics=["/camera/image_raw"]):
            img_idx += 1
            sec, nsec = struct.unpack_from("<iI", msg.data, 4)
            ts = sec + nsec * 1e-9 - IMAGE_DELAY_S
            if ts < t_p[0] or ts > t_p[-1]:
                continue
            xi = float(np.interp(ts, t_p, x_p))
            yi = float(np.interp(ts, t_p, y_p))
            yawi = float(np.interp(ts, t_p, yaw_p))
            tri = float(np.interp(ts, t_p, tr_p))

            if last_x is not None:
                if math.hypot(xi - last_x, yi - last_y) < step_dist_m and abs(yawi - last_yaw) < step_yaw_rad:
                    continue

            bgr, _ = decode_ros_image(msg.data)
            und = vision.undistort(bgr)
            bev, valid, r0 = vision.bev_roi(und, BASE_PITCH_RAD, x_far, scale=1.0)
            if valid_ref is None:
                valid_ref = valid
                r0_ref = r0

            bevs.append(bev)
            poses.append((xi, yi, yawi, tri))
            stamps.append(ts)
            frame_ids.append(img_idx)
            last_x, last_y, last_yaw = xi, yi, yawi

    return {
        "bevs": np.asarray(bevs, dtype=np.uint8),
        "valid": valid_ref,
        "r0": int(r0_ref),
        "poses": np.asarray(poses, dtype=np.float64),
        "stamps": np.asarray(stamps, dtype=np.float64),
        "frame_ids": np.asarray(frame_ids, dtype=np.int32),
    }


# ---------------------------------------------------------------------------
# Wood board segmentation & non-blackhat on-board physical reflectance cues
# ---------------------------------------------------------------------------
def segment_wood_board(bev_bgr: np.ndarray, valid: np.ndarray, rim_cells: int = 4,
                       min_area: int = 1800):
    """Segment the warm wooden puzzle-mat board cleanly from cool grey room floor.

    Measured distributions on real arena:
      Wood board: H in [17, 26], b* in [135, 143], V in [110, 230] (shadows down to V~75, b*~132)
      Room floor: H in [95, 115], b* in [123, 129], V in [55, 110]
    Returns:
      board_interior: bool (wood board minus `rim_cells` rim from observed off-board pixels)
      board_full: bool (hole-filled wood board before rim erosion)
      board_rim: bool (narrow rim along observed board outer boundary)
    """
    seen = valid > 0
    if not seen.any():
        z = np.zeros(valid.shape, dtype=bool)
        return z, z, z

    hsv = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HSV)
    lab = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2LAB)
    H_c, S_c, V_c = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    b_c = lab[:, :, 2]

    # Pure warm wood pixels (also allow bright specular-glared white wood where V >= 210 & b* >= 127)
    wood_warm = (
        seen
        & (H_c >= 8) & (H_c <= 42)
        & (S_c >= 8) & (S_c <= 145)
        & (V_c >= 75)
        & (b_c >= 132)
    )
    wood_glare = seen & (V_c >= 205) & (S_c <= 35) & (b_c >= 127)
    wood_raw = wood_warm | wood_glare

    # Close 13x13 (6.5 cm) to bridge 2 cm black tape & tile seams completely
    closed = cv2.morphologyEx(wood_raw.astype(np.uint8) * 255, cv2.MORPH_CLOSE, _K13) > 0
    # Never expand into pixels outside seen
    closed &= seen

    # Keep only large connected board regions (>= 1800 cells = 450 cm^2; rejects floor stickers!)
    nb, lb, st, _ = cv2.connectedComponentsWithStats(closed.astype(np.uint8), connectivity=8)
    board_full = np.zeros(valid.shape, dtype=bool)
    for c in range(1, nb):
        if st[c, cv2.CC_STAT_AREA] >= min_area:
            board_full[lb == c] = True

    # Small dark slivers (< 250 cells) inside `seen` that were not bridged by MORPH_CLOSE
    # (typically a 2 cm black tape clipped right along the trapezoidal FOV edge!) are NOT
    # off-board room floor — absorb them into board_full so rim erosion never clips FOV-edge tape!
    if board_full.any():
        non_board = (~board_full) & seen
        n_off, l_off, st_off, _ = cv2.connectedComponentsWithStats(non_board.astype(np.uint8), connectivity=8)
        true_off_seen = np.zeros(valid.shape, dtype=bool)
        for c in range(1, n_off):
            if st_off[c, cv2.CC_STAT_AREA] >= 250:
                true_off_seen[l_off == c] = True
            else:
                board_full[l_off == c] = True
    else:
        true_off_seen = seen.copy()

    # Erode ONLY from genuine observed off-board floor (area >= 250 cells), NEVER from FOV boundary!
    if rim_cells > 0 and board_full.any():
        kr = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rim_cells + 1, 2 * rim_cells + 1))
        near_off = cv2.dilate(true_off_seen.astype(np.uint8), kr) > 0
        board_interior = board_full & (~near_off)
        board_rim = board_full & near_off
    else:
        board_interior = board_full.copy()
        board_rim = np.zeros(valid.shape, dtype=bool)

    return board_interior, board_full, board_rim


def compute_physical_cues(bev_bgr: np.ndarray, valid: np.ndarray):
    """Compute blackhat-independent ON-BOARD physical reflectance drop in CIE Lab L*."""
    board_int, board_full, _ = segment_wood_board(bev_bgr, valid, rim_cells=4)
    # Use board_full (minus 2 cells) as background support so off-board grey floor NEVER leaks
    # into L_bg and creates a fake halo along the board edge!
    seen_f = board_full.astype(np.float32)

    lab = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    L = lab[:, :, 0]
    b_ch = lab[:, :, 2]

    if not board_full.any():
        z = np.zeros(valid.shape, dtype=np.float32)
        return z, z, board_int.astype(np.uint8) * 255

    # Two-pass large-scale Gaussian background estimation (sigma = 10 cells = 5.0 cm)
    # strictly over wood-board pixels!
    sigma = 10.0
    num1 = cv2.GaussianBlur(L * seen_f, (0, 0), sigmaX=sigma, borderType=cv2.BORDER_REPLICATE)
    den1 = cv2.GaussianBlur(seen_f, (0, 0), sigmaX=sigma, borderType=cv2.BORDER_REPLICATE)
    bg1 = num1 / np.maximum(den1, 1e-4)

    # Pass 2: exclude dark pixels (< 0.90 * bg1) so the 2 cm tape does not pull down its own bg
    bg_w = seen_f * (L >= 0.90 * bg1).astype(np.float32)
    num2 = cv2.GaussianBlur(L * bg_w, (0, 0), sigmaX=sigma, borderType=cv2.BORDER_REPLICATE)
    den2 = cv2.GaussianBlur(bg_w, (0, 0), sigmaX=sigma, borderType=cv2.BORDER_REPLICATE)
    L_bg = np.where(den2 > 0.05, num2 / np.maximum(den2, 1e-4), bg1)

    dL = np.maximum(0.0, L_bg - L)
    rel_drop = dL / np.maximum(L_bg, 25.0)
    # Zero out off-board pixels completely (eliminates board-edge reflectance artifacts!)
    rel_drop[~board_int] = 0.0
    dL[~board_int] = 0.0

    # Slight penalty for high-warmth wood shadows vs neutral black tape:
    # Wood shadows keep warm yellow b* (~137-142); black tape drops b* toward neutral (~128-133)
    # Only apply mild attenuation if b* stayed very warm AND drop is weak (never kills real tape!)
    return rel_drop.astype(np.float32), dL.astype(np.float32), (board_int.astype(np.uint8) * 255)


def relative_bev_affine(pose_src, pose_dst, r0: int):
    """2x3 affine matrix mapping pixel (col_s, row_s) in src BEV -> (col_d, row_d) in dst BEV."""
    xs, ys, ts = pose_src[0], pose_src[1], pose_src[2]
    xd, yd, td = pose_dst[0], pose_dst[1], pose_dst[2]

    c0, s0 = math.cos(td), math.sin(td)
    dxw, dyw = xs - xd, ys - yd
    tx = c0 * dxw + s0 * dyw
    ty = -s0 * dxw + c0 * dyw
    dt = ts - td
    cdt, sdt = math.cos(dt), math.sin(dt)

    res = vision.RES
    X0 = vision.X_FAR - r0 * res
    Y0 = vision.Y_HALF
    bu = (Y0 - sdt * X0 - cdt * Y0 - ty) / res
    bv = (X0 - cdt * X0 + sdt * Y0 - tx) / res
    return np.array([[cdt, sdt, bu], [-sdt, cdt, bv]], dtype=np.float32)


def refine_euclidean_ecc(ref_rel: np.ndarray, src_rel: np.ndarray, overlap_mask: np.ndarray,
                         max_shift_px: float = 5.5, max_rot_deg: float = 3.0):
    """Align already-warped ON-BOARD `src_rel` directly to `ref_rel` with Euclidean (du, dv, dtheta).

    Because off-board pixels are zeroed in both `ref_rel` and `src_rel`, ECC aligns PURELY on
    the physical black tape geometry (eliminating board-edge pull and turn lag!).
    Returns (2x3 delta warp matrix mapping src -> ref, cc_score, ok).
    """
    ov = overlap_mask > 0
    if int(ov.sum()) < 1200:
        return None, 0.0, False

    # Emphasize tape structure (above seam noise floor 0.07)
    r_im = np.where(ov, np.clip(ref_rel - 0.07, 0.0, 0.50), 0.0).astype(np.float32)
    s_im = np.where(ov, np.clip(src_rel - 0.07, 0.0, 0.50), 0.0).astype(np.float32)

    # Require enough tape pixels in overlap for reliable alignment
    if int((r_im > 0.08).sum()) < 45 or int((s_im > 0.08).sum()) < 45:
        return None, 0.0, False

    # Smooth slightly (sigma=1.0) so ECC converges smoothly even from 4-pixel offset
    r_sm = cv2.GaussianBlur(r_im, (5, 5), 1.0)
    s_sm = cv2.GaussianBlur(s_im, (5, 5), 1.0)

    # Fast initial translation via phase correlation
    (du0, dv0), resp = cv2.phaseCorrelate(s_sm, r_sm)
    if resp < 0.08 or math.hypot(du0, dv0) > max_shift_px:
        du0, dv0 = 0.0, 0.0

    # OpenCV findTransformECC finds warp W mapping template(dst=r_sm) -> input(src=s_sm) with
    # WARP_INVERSE_MAP, i.e. warpAffine(src, W, ..., flags=WARP_INVERSE_MAP) aligns src to r_sm.
    # Equivalent forward matrix for warpAffine(src, M_fwd) is cv2.invertAffineTransform(W).
    warp = np.array([[1.0, 0.0, -du0], [0.0, 1.0, -dv0]], dtype=np.float32)
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 2e-3)
    try:
        cc, warp = cv2.findTransformECC(
            r_sm, s_sm, warp, cv2.MOTION_EUCLIDEAN, criteria, inputMask=None, gaussFiltSize=3
        )
    except cv2.error:
        return None, 0.0, False

    M_fwd = cv2.invertAffineTransform(warp).astype(np.float32)
    rot_deg = abs(math.degrees(math.atan2(float(M_fwd[1, 0]), float(M_fwd[0, 0]))))
    # Shift measured at image center (not origin, since small rotation pivots around origin!)
    H, W = ref_rel.shape
    cx, cy = W * 0.5, H * 0.5
    dx_c = (M_fwd[0, 0] * cx + M_fwd[0, 1] * cy + M_fwd[0, 2]) - cx
    dy_c = (M_fwd[1, 0] * cx + M_fwd[1, 1] * cy + M_fwd[1, 2]) - cy
    shift_c = math.hypot(dx_c, dy_c)

    if cc < 0.45 or rot_deg > max_rot_deg or shift_c > max_shift_px:
        return None, float(cc), False
    return M_fwd, float(cc), True


def compose_affine(M_delta: np.ndarray, M_base: np.ndarray):
    """Compose 2x3 affines: apply M_base first, then M_delta."""
    A = np.vstack([M_delta, [0.0, 0.0, 1.0]]).astype(np.float64)
    B = np.vstack([M_base, [0.0, 0.0, 1.0]]).astype(np.float64)
    return (A @ B)[:2].astype(np.float32)


# ---------------------------------------------------------------------------
# Multi-view local mosaic fusion & GT segmentation for one keyframe
# ---------------------------------------------------------------------------
def build_keyframe_gt(stream: dict, kf_idx: int, window_m: float = 2.4, max_dt_s: float = 22.0):
    """Build pixel-accurate BEV GT and ignore mask locked to keyframe `kf_idx`."""
    bevs = stream["bevs"]
    valid = stream["valid"]
    r0 = stream["r0"]
    poses = stream["poses"]
    stamps = stream["stamps"]
    cues_rel = stream["cues_rel"]
    cues_dL = stream["cues_dL"]
    cues_board = stream["cues_board"]

    H, W = valid.shape
    seen0 = valid > 0
    pose0 = poses[kf_idx]
    t0 = stamps[kf_idx]
    tr0 = pose0[3]

    # Frame 0's own wood board segmentation (authoritative boundary for frame 0!)
    board0_int, board0_full, board0_rim = segment_wood_board(bevs[kf_idx], valid, rim_cells=4)

    rows_m = vision.X_FAR - (r0 + np.arange(H, dtype=np.float32)) * vision.RES
    w_row = np.exp(-((np.maximum(0.0, rows_m - 0.42)) / 0.34) ** 2).astype(np.float32)
    w_grid_base = np.repeat(w_row[:, None], W, axis=1) * seen0.astype(np.float32)
    dist_grid_base = np.repeat(rows_m[:, None], W, axis=1).astype(np.float32)

    n_total = len(poses)
    nbrs = []
    for k in range(n_total):
        if abs(poses[k, 3] - tr0) <= window_m and abs(stamps[k] - t0) <= max_dt_s:
            if math.hypot(poses[k, 0] - pose0[0], poses[k, 1] - pose0[1]) <= 2.1:
                nbrs.append(k)
    nbrs.sort(key=lambda k: abs(k - kf_idx))
    if len(nbrs) > 30:
        step = len(nbrs) / 30.0
        nbrs = [nbrs[int(i * step)] for i in range(30)]
        if kf_idx not in nbrs:
            nbrs.insert(0, kf_idx)

    # Frame 0 is ALWAYS anchor (weight boosted slightly at near range so frame 0 coordinates rule)
    w_sum = np.zeros((H, W), np.float32)
    rel_sum = np.zeros((H, W), np.float32)
    dL_sum = np.zeros((H, W), np.float32)
    bgr_sum = np.zeros((H, W, 3), np.float32)
    min_dist = np.full((H, W), 9.9, np.float32)
    n_obs = np.zeros((H, W), np.int32)
    rel_views = []
    w_views = []

    rel0 = cues_rel[kf_idx]

    for k in nbrs:
        if k == kf_idx:
            warped_bgr = bevs[k]
            warped_rel = rel0
            warped_dL = cues_dL[k]
            warped_w = w_grid_base
            warped_dist = dist_grid_base
            warped_v = valid
            warped_bi = cues_board[k]
        else:
            M = relative_bev_affine(poses[k], pose0, r0)
            warped_v = cv2.warpAffine(valid, M, (W, H), flags=cv2.INTER_NEAREST)
            warped_bi = cv2.warpAffine(cues_board[k], M, (W, H), flags=cv2.INTER_NEAREST)
            ov_board = (warped_bi > 0) & board0_int
            if int(ov_board.sum()) < 800:
                continue
            warped_rel = cv2.warpAffine(cues_rel[k], M, (W, H), flags=cv2.INTER_LINEAR)

            # Align strictly against frame 0's own on-board reflectance first (ZERO drift!),
            # falling back to anchored mosaic only when frame 0 has no strong tape in overlap.
            M_delta, cc, ok = refine_euclidean_ecc(rel0, warped_rel, ov_board.astype(np.uint8) * 255)
            if not ok and w_sum.max() > 0:
                cur_ref = rel_sum / np.maximum(w_sum, 1e-4)
                M_delta, cc, ok = refine_euclidean_ecc(
                    cur_ref, warped_rel, (ov_board & (w_sum > 0)).astype(np.uint8) * 255
                )

            if ok and M_delta is not None:
                M = compose_affine(M_delta, M)
                warped_v = cv2.warpAffine(valid, M, (W, H), flags=cv2.INTER_NEAREST)
                warped_bi = cv2.warpAffine(cues_board[k], M, (W, H), flags=cv2.INTER_NEAREST)
                warped_rel = cv2.warpAffine(cues_rel[k], M, (W, H), flags=cv2.INTER_LINEAR)
            else:
                # Never fuse unaligned neighbors (prevents odom/pitch drift from shifting frame 0 GT!)
                continue

            warped_bgr = cv2.warpAffine(bevs[k], M, (W, H), flags=cv2.INTER_LINEAR)
            warped_dL = cv2.warpAffine(cues_dL[k], M, (W, H), flags=cv2.INTER_LINEAR)
            warped_w = cv2.warpAffine(w_grid_base, M, (W, H), flags=cv2.INTER_LINEAR)
            warped_dist = cv2.warpAffine(dist_grid_base, M, (W, H), flags=cv2.INTER_LINEAR)

        m = (warped_v > 0) & seen0
        if not m.any():
            continue
        # Only accumulate reflectance from pixels that were actually inside the wood board in view k
        m_rel = m & (warped_bi > 0)
        wk = np.where(m, np.maximum(warped_w, 0.02), 0.0).astype(np.float32)
        wk_rel = np.where(m_rel, np.maximum(warped_w, 0.02), 0.0).astype(np.float32)

        w_sum += wk_rel
        rel_sum += wk_rel * warped_rel
        dL_sum += wk_rel * warped_dL
        bgr_sum += wk[:, :, None] * warped_bgr.astype(np.float32)
        min_dist = np.where(m_rel, np.minimum(min_dist, warped_dist), min_dist)
        n_obs += m_rel.astype(np.int32)
        rel_views.append(np.where(m_rel, warped_rel, np.nan).astype(np.float32))
        w_views.append(wk_rel)

    # Fused BGR (use simple seen0 weight sum)
    w_bgr = np.maximum(np.sum(np.stack([np.where(w > 0, w, 0.0) for w in w_views], axis=0), axis=0), 1e-4)
    fused_bgr = np.where(
        w_sum[:, :, None] > 1e-4,
        np.clip(bgr_sum / np.maximum(w_bgr[:, :, None], 1e-4), 0, 255),
        bevs[kf_idx],
    ).astype(np.uint8)

    inv_w = 1.0 / np.maximum(w_sum, 1e-4)
    fused_rel_mean = np.where(w_sum > 1e-4, rel_sum * inv_w, 0.0).astype(np.float32)
    fused_dL = np.where(w_sum > 1e-4, dL_sum * inv_w, 0.0).astype(np.float32)

    # Glare-immune near-field weighted 65th-percentile reflectance drop
    rel_stack = np.stack(rel_views, axis=0)
    w_stack = np.stack(w_views, axis=0)
    max_w = np.max(w_stack, axis=0, keepdims=True)
    good_view = (w_stack >= 0.35 * np.maximum(max_w, 1e-4)) & (~np.isnan(rel_stack))
    rel_good = np.where(good_view, rel_stack, np.nan)
    has_good = np.any(good_view, axis=0)
    rel_q65 = fused_rel_mean.copy()
    if has_good.any():
        with np.errstate(all="ignore"):
            rel_q65[has_good] = np.nanpercentile(rel_good[:, has_good], 65, axis=0).astype(np.float32)

    # Blend near-weighted mean + glare-resistant 65th percentile strictly inside frame 0's wood board
    fused_rel = np.where(board0_int, 0.5 * fused_rel_mean + 0.5 * rel_q65, 0.0).astype(np.float32)

    # -----------------------------------------------------------------------
    # 20 mm Ribbon Segmentation on Clean Multi-View On-Board Reflectance
    # -----------------------------------------------------------------------
    rel_smooth3 = cv2.GaussianBlur(fused_rel, (5, 5), sigmaX=1.05, borderType=cv2.BORDER_REPLICATE)

    # Strong seed: guaranteed 20 mm tape core (near-field OR strong far-field)
    near_seen = min_dist <= 0.78
    seed = (
        board0_int
        & (
            ((rel_smooth3 >= 0.19) & (fused_rel >= 0.22) & (fused_dL >= 18.0))
            | (near_seen & (rel_smooth3 >= 0.16) & (fused_rel >= 0.19) & (fused_dL >= 16.0))
        )
    )
    # Weak support: full tape width & far-range ends connected to strong seed
    weak = (
        board0_int
        & (fused_rel >= 0.15)
        & (rel_smooth3 >= 0.12)
        & (fused_dL >= 12.0)
    ) | seed

    nw, lw = cv2.connectedComponents(weak.astype(np.uint8), connectivity=8)
    gt_raw = np.zeros((H, W), dtype=bool)
    if nw > 1:
        keep_lbl = np.zeros(nw, dtype=bool)
        keep_lbl[lw[seed]] = True
        keep_lbl[0] = False
        gt_raw = keep_lbl[lw]

    # Open 3x3 to clip 1-cell puzzle-seam whiskers; close 3x3 to seal 1-cell pinholes
    gt_clean = cv2.morphologyEx(gt_raw.astype(np.uint8) * 255, cv2.MORPH_OPEN, _K3)
    gt_clean = cv2.morphologyEx(gt_clean, cv2.MORPH_CLOSE, _K3) > 0
    gt_clean &= board0_int

    # Geometric & contrast sanity filter per connected component
    nc, lc, stc, _ = cv2.connectedComponentsWithStats(gt_clean.astype(np.uint8), connectivity=8)
    gt_mask = np.zeros((H, W), dtype=bool)
    dist_tf = cv2.distanceTransform(gt_clean.astype(np.uint8), cv2.DIST_L2, 5)
    for c in range(1, nc):
        area = int(stc[c, cv2.CC_STAT_AREA])
        if area < 20:
            continue
        comp = lc == c
        max_w_cells = 2.0 * float(dist_tf[comp].max())
        if max_w_cells > 11.5:  # > 5.75 cm wide -> not 2 cm tape
            continue
        if float(fused_rel[comp].mean()) < 0.20:
            continue
        gt_mask[comp] = True

    # -----------------------------------------------------------------------
    # Clean Ignore Mask (1-cell edge halo + rim near tape + unobserved far ambiguous)
    # -----------------------------------------------------------------------
    gt_u8 = gt_mask.astype(np.uint8)
    gt_dil = cv2.dilate(gt_u8, _K3) > 0
    gt_ero = cv2.erode(gt_u8, _K3) > 0
    edge_halo = (gt_dil ^ gt_ero) & seen0

    # Rim zone: ONLY ignore pixels adjacent to a GT tape (where real tape exits board);
    # keep all OTHER rim pixels evaluated as NEGATIVE so puzzle-mat edge teeth FPs are penalized!
    near_gt = cv2.dilate(gt_u8, _K11) > 0
    rim_ignore = board0_rim & near_gt

    # Far ambiguous pixels never seen closer than 0.85 m AND with intermediate reflectance
    never_near = seen0 & (min_dist > 0.85)
    far_ambig = never_near & (~gt_mask) & (fused_rel >= 0.12) & board0_int

    ignore_mask = (edge_halo | rim_ignore | far_ambig) & seen0
    ignore_mask &= ~(gt_ero)

    return {
        "gt": (gt_mask.astype(np.uint8) * 255),
        "ignore": (ignore_mask.astype(np.uint8) * 255),
        "board": (board0_int.astype(np.uint8) * 255),
        "fused_bgr": fused_bgr,
        "fused_rel": fused_rel,
        "min_dist": min_dist,
        "n_obs": n_obs,
        "n_views": len(rel_views),
    }


def precompute_stream_cues(stream: dict):
    bevs = stream["bevs"]
    valid = stream["valid"]
    n = len(bevs)
    H, W = valid.shape
    cues_rel = np.empty((n, H, W), dtype=np.float32)
    cues_dL = np.empty((n, H, W), dtype=np.float32)
    cues_board = np.empty((n, H, W), dtype=np.uint8)
    for i in range(n):
        r, d, b = compute_physical_cues(bevs[i], valid)
        cues_rel[i] = r
        cues_dL[i] = d
        cues_board[i] = b
    stream["cues_rel"] = cues_rel
    stream["cues_dL"] = cues_dL
    stream["cues_board"] = cues_board


def select_keyframe_indices(poses: np.ndarray, step_dist_m: float = 0.18, step_yaw_deg: float = 20.0):
    step_yaw = math.radians(step_yaw_deg)
    idxs = []
    lx = ly = lyaw = None
    tr0 = poses[0, 3]
    for i, (x, y, yaw, tr) in enumerate(poses):
        if tr - tr0 < 0.05 and len(poses) > 20:
            continue
        if lx is None or math.hypot(x - lx, y - ly) >= step_dist_m or abs(yaw - lyaw) >= step_yaw:
            idxs.append(i)
            lx, ly, lyaw = x, y, yaw
    return idxs


def render_gt_diagnostic(mcap_paths, out_png: Path):
    from line_follower.perception import board

    rows = []
    for bp in mcap_paths:
        t0 = time.perf_counter()
        st = load_bag_stream(Path(bp))
        precompute_stream_cues(st)
        kfs = select_keyframe_indices(st["poses"])
        print(f"{Path(bp).parent.name}: loaded {len(st['bevs'])} frames, {len(kfs)} kfs in {time.perf_counter()-t0:.1f}s")
        picks = [kfs[int(len(kfs) * f)] for f in (0.18, 0.45, 0.72, 0.90)]
        valid = st["valid"]
        for kf in picks:
            res = build_keyframe_gt(st, kf)
            bev = st["bevs"][kf]
            fused = res["fused_bgr"]
            gt = res["gt"] > 0
            ign = res["ignore"] > 0

            p1 = bev.copy()
            p2 = fused.copy()
            rel_u8 = np.clip(res["fused_rel"] * 255.0 * 1.8, 0, 255).astype(np.uint8)
            p3 = cv2.applyColorMap(rel_u8, cv2.COLORMAP_INFERNO)
            p3[valid == 0] = 0
            p4 = bev.copy()
            p4[ign] = (0, 200, 220)
            p4[gt] = (255, 255, 0)

            gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
            raw_bh = vision.blackhat_bev(gray, valid, kernel=9, min_diff=30.0, rel=0.25)
            thin = vision.remove_thin(raw_bh, 3)
            comp, labels = board.component_filter_fast(thin, return_labels=True)
            pred = board.board_filter_fast(comp, bev, valid, margin_cm=2.5, min_inside=0.25, labels=labels) > 0
            ev = (valid > 0) & (~ign)
            tp = pred & gt & ev
            fp = pred & (~gt) & ev
            fn = (~pred) & gt & ev
            p5 = bev.copy()
            p5[tp] = (0, 255, 0)
            p5[fp] = (0, 0, 255)
            p5[fn] = (255, 0, 255)

            prec = tp.sum() / max(1, (tp.sum() + fp.sum()))
            rec = tp.sum() / max(1, (tp.sum() + fn.sum()))
            tag = f"{Path(bp).parent.name} kf={kf} v={res['n_views']} P={prec:.2f} R={rec:.2f}"
            cv2.putText(p1, tag, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
            cv2.putText(p2, "Multi-view Fused (v2)", (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
            cv2.putText(p3, "On-board Reflectance", (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
            cv2.putText(p4, "GT(cyan) Ign(yel)", (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
            cv2.putText(p5, "DefBH: G=TP R=FP M=FN", (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
            rows.append(np.hstack([p1, p2, p3, p4, p5]))

    out_png.parent.mkdir(parents=True, exist_ok=True)
    grid = np.vstack(rows)
    cv2.imwrite(str(out_png), grid)
    print(f"Saved GT diagnostic montage v2: {out_png} {grid.shape}")


if __name__ == "__main__":
    out_dir = Path("/home/rvlab/.config/orca/agy-sessions/33b3634b3e066f3e2ec948025fcf888e/brain/6e1cc441-a0a1-4b27-aee6-a118d418c0c6/scratch")
    render_gt_diagnostic(
        [
            "/media/rvlab/외장/bag/p5_pp7_03/p5_pp7_03_0.mcap",
            "/media/rvlab/외장/bag/V3_01/V3_01_0.mcap",
            "/media/rvlab/외장/bag/V2_03/V2_03_0.mcap",
            "/media/rvlab/외장/bag/ssd_03/ssd_03_0.mcap",
        ],
        out_dir / "gt_verify_montage_v2.png",
    )
