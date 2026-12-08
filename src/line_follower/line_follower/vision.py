"""Vision helpers: camera image -> bird's-eye-view (BEV) line mask on the ground plane.

Robot frame: x forward from the wheel axle, y to the left.
Camera: 76 mm ahead of the axle, 103 mm above the ground, looking straight ahead.

LF_CAMERA_CALIB names a YAML file with real-camera intrinsics / mounting; if set it
overrides the defaults below at import time (fx, cx, cy, cam_h, cam_x, pitch, roll, yaw, dist).
"""
import math
import os

import numpy as np
import cv2

CAM_X = 0.076
CAM_H = 0.103
HFOV = 1.085595
W, H = 640, 480
FX = (W / 2.0) / math.tan(HFOV / 2.0)
CX, CY = (W - 1) / 2.0, (H - 1) / 2.0
MOUNT_PITCH = 0.0            # camera pitch relative to the BODY [rad], positive = nose up (calib 'pitch';
                             # calibrate_camera.py mount stores ground pitch minus the body pitch at capture)
MOUNT_ROLL = 0.0             # camera roll about its optical axis [rad] (calib 'roll', same sign as mount reports)
MOUNT_YAW = 0.0              # camera yaw relative to the BODY [rad], positive = optical axis turned left (calib
                             # 'yaw'; ground-plane rotation about the camera, as in calib_real_1208's fit)
CALIB_FILE = ''              # LF_CAMERA_CALIB value used for this import ('' = defaults)
_DIST = ()                   # OpenCV distortion coefficients (k1, k2, p1, p2[, k3])

CALIB_FILE = os.environ.get('LF_CAMERA_CALIB', '')
if CALIB_FILE:
    try:
        import yaml

        with open(CALIB_FILE, encoding='utf-8') as _f:
            _calib = yaml.safe_load(_f)
    except Exception as _exc:
        raise ValueError(f'camera calibration {CALIB_FILE!r}: {_exc}') from _exc
    if _calib is None:
        _calib = {}
    if not isinstance(_calib, dict):
        raise ValueError(f'camera calibration {CALIB_FILE!r}: expected a mapping at top level')
    try:
        if _calib.get('fx') is not None:
            FX = float(_calib['fx'])
            HFOV = 2.0 * math.atan((W / 2.0) / FX)
        if _calib.get('cx') is not None:
            CX = float(_calib['cx'])
        if _calib.get('cy') is not None:
            CY = float(_calib['cy'])
        if _calib.get('cam_h') is not None:
            CAM_H = float(_calib['cam_h'])
        if _calib.get('cam_x') is not None:
            CAM_X = float(_calib['cam_x'])
        if _calib.get('pitch') is not None:
            MOUNT_PITCH = float(_calib['pitch'])
        if _calib.get('roll') is not None:
            MOUNT_ROLL = float(_calib['roll'])
        if _calib.get('yaw') is not None:
            MOUNT_YAW = float(_calib['yaw'])
        if _calib.get('dist') is not None:
            _DIST = tuple(float(v) for v in _calib['dist'])
    except (TypeError, ValueError, ZeroDivisionError) as _exc:
        raise ValueError(f'camera calibration {CALIB_FILE!r}: {_exc}') from _exc

RES = 0.005                  # metres per BEV / map cell
X_NEAR = float(os.environ.get('LF_X_NEAR', '0.31'))   # nearest ground written (from the axle); the image bottom row is ~0.304 m
# LF_X_FAR (dev experiments): how far ahead the BEV reaches; the camera sees further
X_FAR = float(os.environ.get('LF_X_FAR', '1.3'))     # V7 (2026-11-27): wide view, was 0.85
Y_HALF = float(os.environ.get('LF_Y_HALF', '0.8'))   # V7: wide view, was 0.55   # LF_Y_HALF: half width of the BEV / map write [m]
BW = int(round(2 * Y_HALF / RES))
BH = int(round((X_FAR - X_NEAR) / RES))


_undistort_maps = {}


def undistort(img):
    """Remove lens distortion when a calibration supplied coefficients; else return img itself."""
    if not _DIST:
        return img
    h, w = img.shape[:2]
    maps = _undistort_map(h, w)
    return cv2.remap(img, maps[0], maps[1], interpolation=cv2.INTER_LINEAR)


def _undistort_map(h, w):
    maps = _undistort_maps.get((h, w))
    if maps is None:
        k = np.array([[FX, 0.0, CX], [0.0, FX, CY], [0.0, 0.0, 1.0]], np.float64)
        maps = cv2.initUndistortRectifyMap(k, np.array(_DIST, np.float64), None, k, (w, h),
                                           cv2.CV_16SC2)
        _undistort_maps[(h, w)] = maps
    return maps


def undistort_roi(img, theta=0.0, x_max=None, margin=None):
    """undistort() of only the image box the ground ROI projects to (vision._roi_box, the crop bev_roi / roi_view
    take at scale 1); pixels outside that box are 0. remap is per pixel, so the box is bit-identical to
    undistort(img) there. Use only when nothing reads the image outside the ROI (rule plugin, near_scale 1,
    no far band / obstacle detector; the shade test reads roi_view at scale 1, the same box)."""
    if not _DIST:
        return img
    h, w = img.shape[:2]
    if (h, w) != (H, W):
        return undistort(img)
    x_max = X_FAR if x_max is None else x_max
    u0, u1, v0, v1 = _roi_box(theta, x_max, ROI_MARGIN if margin is None else margin)
    if (u0, u1, v0, v1) == (0, W, 0, H):
        return undistort(img)
    maps = _undistort_map(h, w)
    out = np.zeros_like(img)
    out[v0:v1, u0:u1] = cv2.remap(img, maps[0][v0:v1, u0:u1], maps[1][v0:v1, u0:u1],
                                  interpolation=cv2.INTER_LINEAR)
    return out


_SRC_ROWS = {}


def roi_src_rows(theta=0.0, x_max=None, margin=None):
    """Rows [lo, hi) of the distorted H x W image that undistort_roi reads (bilinear: rows y and y + 1 of the
    integer map). The whole image when the ROI box is the whole frame."""
    x_max = X_FAR if x_max is None else x_max
    box = _roi_box(theta, x_max, ROI_MARGIN if margin is None else margin)
    r = _SRC_ROWS.get(box)
    if r is None:
        u0, u1, v0, v1 = box
        ys = _undistort_map(H, W)[0][v0:v1, u0:u1, 1]
        r = (max(int(ys.min()), 0), min(int(ys.max()) + 2, H)) if ys.size else (0, H)
        if len(_SRC_ROWS) >= 8:
            _SRC_ROWS.clear()
        _SRC_ROWS[box] = r
    return r


def gray_roi(bgr, theta=0.0, x_max=None, margin=None):
    """cv2.cvtColor(bgr, COLOR_BGR2GRAY) of only the rows undistort_roi reads (other rows 0). Both are per pixel,
    so undistort_roi(gray_roi(bgr, ...), ...) equals undistort_roi(cvtColor(bgr), ...) bit for bit. Use only where
    undistort_roi is the sole reader of the gray image (stage.py roi_only)."""
    if not _DIST or bgr.shape[:2] != (H, W):
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    lo, hi = roi_src_rows(theta, x_max, margin)
    if (lo, hi) == (0, H):
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    g = np.zeros((H, W), np.uint8)
    g[lo:hi] = cv2.cvtColor(bgr[lo:hi], cv2.COLOR_BGR2GRAY)
    return g


def apply_roll(u, v, roll=None):
    """Pixel (u, v) of a level camera -> pixel of the camera rolled by `roll` [rad] about its
    optical axis (a rotation of the image about the principal point, fx = fy). Scalars or arrays.
    roll 0 returns the inputs unchanged."""
    r = MOUNT_ROLL if roll is None else roll
    if r == 0.0:
        return u, v
    c, s = math.cos(r), math.sin(r)
    du, dv = u - CX, v - CY
    return CX + c * du - s * dv, CY + s * du + c * dv


def camera_ground(x, y, yaw=None):
    """Robot-frame ground point -> (forward, left) [m] from the camera along its yawed axis.
    yaw 0 (the default without a calibration 'yaw') returns (x - CAM_X, y) exactly."""
    a = MOUNT_YAW if yaw is None else yaw
    xc = x - CAM_X
    if a == 0.0:
        return xc, y
    c, s = math.cos(a), math.sin(a)
    return c * xc + s * y, -s * xc + c * y


def ground_to_image(x, y, theta=0.0):
    """Ground point in the robot frame -> pixel (u, v); camera yawed by MOUNT_YAW, pitched up by
    theta [rad] and rolled by MOUNT_ROLL."""
    xc, yc = camera_ground(x, y)
    zc = xc * math.cos(theta) - CAM_H * math.sin(theta)
    return apply_roll(CX - FX * yc / zc, CY + FX * (xc * math.sin(theta) + CAM_H * math.cos(theta)) / zc)


_GP = [(X_FAR, Y_HALF), (X_FAR, -Y_HALF), (X_NEAR, -Y_HALF), (X_NEAR, Y_HALF)]
_DST = np.float32([[0, 0], [BW - 1, 0], [BW - 1, BH - 1], [0, BH - 1]])
_ONES = np.full((H, W), 255, np.uint8)
# the view edge is eroded by this many cells: edge pixels mix with outside the image and the black-hat
# reads them as dark bands (val frames: 7 -> 3 cells +6 % area, gained strip precision 0.945; 2 cells 0.731)
VIEW_ERODE = int(os.environ.get('LF_VIEW_ERODE', '7'))
_ERODE = np.ones((VIEW_ERODE, VIEW_ERODE), np.uint8)

# The camera range is one fixed ground rectangle (x_near..x_far_flat, +-y_half). Only the image
# rows/cols that rectangle projects to are warped and filtered (the ROI crop). ROI_MARGIN is how
# many BEV cells of context are kept on each side of that rectangle so the filters at the ROI edge
# see the same neighbourhood as the old full-frame path. It is the largest half-size among:
#   * view validity erosion VIEW_ERODE 7 -> radius 3 cells
#   * black-hat closing disc rule.bh_kernel 9 -> radius 4 cells (larger bh_kernel2 -> up to ~10)
#   * board background medianBlur 11 -> radius 5 cells, plus board rim rule.board_margin_cm 2.5
#     -> 5 cells
#   * thin opening rule.thin_open 3 -> radius 1 cell
#   * bilinear sampling at the crop edge -> 1-2 cells
# 10 + 2 = 12 cells suffice; 16 gives slack for a larger bh_kernel2 / board margin.
ROI_MARGIN = 16


def _roi_box(theta, x_max, margin=ROI_MARGIN):
    """Image pixel box (u0, u1, v0, v1) the ground ROI + margin projects to."""
    x_far = min(X_FAR, x_max + margin * RES)
    x_near = max(0.0, X_NEAR - margin * RES)
    y = Y_HALF + margin * RES
    us, vs = [], []
    for gx in (x_far, x_near):
        for gy in (y, -y):
            u, v = ground_to_image(gx, gy, theta)
            us.append(u)
            vs.append(v)
    if not all(math.isfinite(w) for w in us + vs):
        return 0, W, 0, H
    # A corner at or behind the camera plane (e.g. X_NEAR below CAM_X) makes the projected box
    # spuriously wide/full. The full-frame warp already covers such a ground point, so fall back
    # to the whole frame to stay bit-identical to bev_warp.
    for gx in (x_far, x_near):
        for gy in (y, -y):
            if camera_ground(gx, gy)[0] * math.cos(theta) - CAM_H * math.sin(theta) <= 0.0:
                return 0, W, 0, H
    u0 = max(0, int(math.floor(min(us))) - 2)
    u1 = min(W, int(math.ceil(max(us))) + 3)
    v0 = max(0, int(math.floor(min(vs))) - 2)
    v1 = min(H, int(math.ceil(max(vs))) + 3)
    if u1 - u0 < 2 or v1 - v0 < 2:
        return 0, W, 0, H
    return u0, u1, v0, v1


def roi_row0(x_max=X_FAR, margin=ROI_MARGIN):
    """First full-BEV row the cropped warp writes (rows above it are the margin / unused far rows)."""
    cut = int((X_FAR - x_max) / RES) if x_max < X_FAR else 0
    return max(0, cut - int(margin))


def roi_view(img, theta=0.0, x_max=X_FAR, scale=1.0, margin=ROI_MARGIN):
    """Crop `img` to the ROI projection and return (crop, homography, r0).

    The homography maps crop pixels to a BEV array of shape (BH - r0, BW); paste it at row r0.
    The projection itself is the same as bev_warp (same ground corners -> same BEV grid), only the
    source is translated to the crop origin, so the BEV coordinates do not change.
    """
    u0, u1, v0, v1 = _roi_box(theta, x_max, margin)
    if scale != 1.0:
        # INTER_AREA reduction averages whole blocks aligned to pixel 0; start the crop on a
        # block boundary so crop->resize matches the full-frame resize->warp result exactly.
        blk = max(1, int(round(1.0 / scale)))
        u0 -= u0 % blk
        v0 -= v0 % blk
    crop = img[v0:v1, u0:u1]
    if scale != 1.0:
        crop = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    r0 = roi_row0(x_max, margin)
    src = np.float32([ground_to_image(x, y, theta) for x, y in _GP]) * scale
    m = cv2.getPerspectiveTransform(src, _DST)
    if r0 > 0:
        m = np.float64([[1, 0, 0], [0, 1, -r0], [0, 0, 1]]) @ m
    m = m @ np.float64([[1, 0, u0 * scale], [0, 1, v0 * scale], [0, 0, 1]])
    return crop, m, r0


_VALID_CACHE = {}


def bev_roi(img, theta=0.0, x_max=X_FAR, scale=1.0, margin=ROI_MARGIN):
    """BEV warp of the ROI crop only: (bev, valid, r0) with rows full-BEV r0..BH-1."""
    crop, m, r0 = roi_view(img, theta, x_max, scale, margin)
    h = BH - r0
    if crop.size == 0:
        return (np.zeros((h, BW) + img.shape[2:], img.dtype),
                np.zeros((h, BW), np.uint8), r0)
    # the validity mask depends only on the geometry (fixed camera pitch: the same every frame): cached
    key = (float(theta), float(x_max), float(scale), int(margin), crop.shape[:2], m.tobytes())
    valid = _VALID_CACHE.get(key)
    if valid is None:
        valid = cv2.warpPerspective(np.full(crop.shape[:2], 255, np.uint8), m, (BW, h),
                                    flags=cv2.INTER_NEAREST)
        valid = cv2.erode(valid, _ERODE, borderValue=0)
        cut = int((X_FAR - x_max) / RES) if x_max < X_FAR else 0
        if cut > r0:
            valid[:cut - r0] = 0
        if len(_VALID_CACHE) >= 8:
            _VALID_CACHE.clear()
        _VALID_CACHE[key] = valid
    bev = cv2.warpPerspective(crop, m, (BW, h), flags=cv2.INTER_LINEAR)
    return bev, valid.copy(), r0


def bev_to_robot(col, row):
    return X_FAR - row * RES, Y_HALF - col * RES


def bev_warp(img, theta=0.0, x_max=X_FAR, scale=1.0):
    """Camera-image-sized array -> (BEV image, BEV validity mask 0/255).

    Shared by every perception plugin so they all write the same ground grid.
    theta is the nose-up pitch of the camera relative to the ground [rad].
    Only ground closer than x_max is reported as seen (far cells are the most
    sensitive to pitch errors).
    scale: img is the camera image resized by this factor (0.5 = 320x240).
    """
    src = np.float32([ground_to_image(x, y, theta) for x, y in _GP]) * scale
    m = cv2.getPerspectiveTransform(src, _DST)
    ones = _ONES if scale == 1.0 else np.full(img.shape[:2], 255, np.uint8)
    cut = int((X_FAR - x_max) / RES) if x_max < X_FAR else 0
    # rows beyond x_max are never reported: warp only from just above them (the BEV may reach far
    # past the flat view for the raised deck, LF_X_FAR, so this skips most of it on level ground)
    r0 = max(0, cut - VIEW_ERODE - 2)
    if r0 > 0:
        m = np.float64([[1, 0, 0], [0, 1, -r0], [0, 0, 1]]) @ m
    valid = np.zeros((BH, BW), np.uint8)
    valid[r0:] = cv2.warpPerspective(ones, m, (BW, BH - r0), flags=cv2.INTER_NEAREST)
    valid[r0:] = cv2.erode(valid[r0:], _ERODE, borderValue=0)
    if cut:
        valid[:cut, :] = 0
    bev = np.zeros((BH, BW) + img.shape[2:], img.dtype)
    bev[r0:] = cv2.warpPerspective(img, m, (BW, BH - r0), flags=cv2.INTER_LINEAR)
    return bev, valid


def line_mask(gray, theta=0.0, x_max=X_FAR, thresh_cap=125.0, scale=1.0):
    """Gray camera image -> (BEV line mask, BEV validity mask), both 0/255 (rule plugin).
    scale < 1: work on the image downscaled by this factor (near range, low resolution).
    Only the ROI crop is warped (bev_roi); the output keeps the full BEV shape."""
    bev, valid_sub, r0 = bev_roi(gray, theta, x_max, scale)
    valid = np.zeros((BH, BW), np.uint8)
    valid[r0:] = valid_sub
    line = np.zeros((BH, BW), np.uint8)
    seen = valid_sub > 0
    if not seen.any():
        return line, valid
    # the line is black on a bright mat: anything much darker than the typical ground
    t = min(thresh_cap, 0.62 * float(np.median(bev[seen])))
    line[r0:] = ((bev < t) & seen).astype(np.uint8) * 255
    return line, valid


def line_mask_blackhat(gray, theta=0.0, x_max=X_FAR, scale=1.0, kernel=9, min_diff=30.0, rel=0.25, kernel2=0,
                       edge_fill=0):
    """Gray camera image -> (BEV line mask, BEV validity mask) by local contrast (black-hat).

    The ground brightness around each BEV cell is estimated with a morphological closing over a
    `kernel`-cell disc (wider than the 2 cm line, 4 cells); a cell is line when it is darker than
    that local ground by more than `min_diff` grey levels and by more than `rel` of it. Unlike the
    global threshold (0.62 x median, capped at 125) this keeps working when the whole image gets
    brighter or darker (auto exposure, gamma), and blobs wider than the kernel (shadows) become
    their own background instead of a false line.
    """
    # Only the image rows/cols the ROI projects to are warped and tested; rows above x_max are
    # never reported (valid is zero there) so this is the same result inside the ROI.
    bev, valid_sub, r0 = bev_roi(gray, theta, x_max, scale)
    line = np.zeros((BH, BW), np.uint8)
    valid = np.zeros((BH, BW), np.uint8)
    line[r0:] = blackhat_bev(bev, valid_sub, kernel, min_diff, rel, kernel2, edge_fill)
    valid[r0:] = valid_sub
    return line, valid


def blackhat_bev(bev, valid, kernel=9, min_diff=30.0, rel=0.25, kernel2=0, edge_fill=0):
    """The black-hat line test on a BEV grey image (any projection: plane or terrain profile).

    edge_fill: what the closing sees outside the view. 0 = the median ground (no artificial dark
    border); 1 = the nearest seen pixel, so a dark area cut by the view edge (the floor beyond the
    mat edge, seen as a thin strip at the far edge) stays wide instead of looking like a thin line."""
    seen = valid > 0
    if not seen.any():
        return np.zeros(valid.shape, np.uint8)
    # only the rows with seen cells (+ a kernel of context) need the closing: on flat ground the far
    # rows beyond x_far and on a slope most of the BEV are unseen
    k_ctx = 2 * max(int(kernel), int(kernel2 or 0)) + 2
    rows_seen = np.flatnonzero(seen.any(axis=1))
    r0, r1 = max(0, rows_seen[0] - k_ctx), min(seen.shape[0], rows_seen[-1] + 1 + k_ctx)
    if r0 > 0 or r1 < seen.shape[0]:
        out = np.zeros(valid.shape, np.uint8)
        out[r0:r1] = blackhat_bev(bev[r0:r1], valid[r0:r1], kernel, min_diff, rel, kernel2, edge_fill)
        return out
    fill = bev.copy()
    if edge_fill and not seen.all():
        _, lab = cv2.distanceTransformWithLabels((~seen).astype(np.uint8), cv2.DIST_L2, 3,
                                                 labelType=cv2.DIST_LABEL_PIXEL)
        vals = np.zeros(int(lab.max()) + 1, bev.dtype)
        vals[lab[seen]] = bev[seen]
        fill[~seen] = vals[lab[~seen]]
    else:
        fill[~seen] = int(np.median(bev[seen]))   # no artificial dark border at the view edge
    disc = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(kernel), int(kernel)))
    ground = cv2.morphologyEx(fill, cv2.MORPH_CLOSE, disc).astype(np.float32)
    if kernel2 and int(kernel2) > int(kernel):
        # a second, larger disc for lines wider than the first one can close (kernel 9 = 4.5 cm);
        # the ground is the brighter of the two estimates, so the narrow test is unchanged
        disc2 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(kernel2), int(kernel2)))
        ground = np.maximum(ground, cv2.morphologyEx(fill, cv2.MORPH_CLOSE, disc2).astype(np.float32))
    diff = ground - fill.astype(np.float32)
    return (((diff > min_diff) & (diff > rel * ground)) & seen).astype(np.uint8) * 255


def remove_wide(mask, max_width_m):
    """Remove connected components of a BEV line mask thicker than max_width_m [m].

    The true line is 2 cm wide (4 cells at RES = 5 mm). For every connected component
    the distance transform gives its largest inscribed-circle radius r, so its thickness
    is 2*r*RES regardless of the direction the line runs. Components thicker than
    max_width_m are removed WHOLE rather than only their thick core: a shadow blob often
    has a ragged 1-2 cell rim that would otherwise survive as a false thin line, while a
    real line joined to a blob is already corrupted at that junction.
    max_width_m <= 0 disables the filter and returns the mask unchanged (bit-identical).
    """
    if max_width_m <= 0.0:
        return mask
    binary = (mask > 0).astype(np.uint8)
    n, labels, _, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    if n <= 1:
        return mask.copy()
    dist = cv2.distanceTransform(binary, cv2.DIST_L2, 5)
    out = mask.copy()
    limit = max_width_m / RES                    # remove when 2*r > max_width_m/RES
    for label in range(1, n):
        component = labels == label
        if 2.0 * float(dist[component].max()) > limit:
            out[component] = 0
    return out


def remove_thin(mask, cells):
    """Morphological opening of a BEV line mask with a disc of `cells` cells: marks thinner than the
    disc go (tile seams: a 22 cm grid of 1-4 mm dark joints that the black-hat test reads as lines),
    the 2 cm (4-cell) line stays. cells <= 1 returns the mask unchanged (bit-identical)."""
    if int(cells) <= 1:
        return mask
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(cells), int(cells))))


_SAT_LUT = None


def saturation_u8(bgr):
    """uint8 saturation 255 (max-min)/(max+1) of a BGR image, per pixel.

    Same float32 formula as the original numpy version, evaluated once for all 256 x 256 (max, min)
    pairs into a table: bit-identical output, ~12x faster than numpy max/min over the channel axis
    (3.9 -> 0.3 ms on the 640x168 ROI crop, x86 single thread)."""
    global _SAT_LUT
    if _SAT_LUT is None:
        mx, mn = np.meshgrid(np.arange(256, dtype=np.float32), np.arange(256, dtype=np.float32), indexing='ij')
        _SAT_LUT = np.clip(255.0 * (mx - mn) / (mx + 1.0), 0, 255).astype(np.uint8)
    b, g, r = cv2.split(bgr)
    return _SAT_LUT[cv2.max(cv2.max(b, g), r), cv2.min(cv2.min(b, g), r)]


def reject_shaded(line, valid, bgr, theta=0.0, x_max=X_FAR, scale=1.0, ratio=2.5, min_ground=0.06):
    """Drop line cells that look like shaded mat rather than black paint.

    A shadow darkens the mat but keeps its colour, so its saturation (max-min)/max rises far above
    the lit mat's; black paint stays near grey. The saturation image is warped like the line mask
    and line cells above `ratio` x the ground's median saturation are dropped. On a mat without
    colour (median saturation < min_ground) nothing can be told apart and the mask is returned
    unchanged. Isaac harsh light (0-255): lit mat ~24, black line ~33, shadow ~87."""
    if ratio <= 0.0:
        return line
    # crop first: only the ROI saturation is warped, same as the line mask
    crop, m, r0 = roi_view(bgr, theta, x_max, scale)
    sat = saturation_u8(crop)
    sbev = cv2.warpPerspective(sat, m, (BW, BH - r0), flags=cv2.INTER_LINEAR)
    lsub = line[r0:]
    ground = (valid[r0:] > 0) & (lsub == 0)
    if not ground.any():
        return line
    g = float(np.median(sbev[ground]))
    if g < 255.0 * min_ground:
        return line
    out = line.copy()
    out[r0:] = np.where(sbev.astype(np.float32) > ratio * g, 0, lsub).astype(np.uint8)
    return out


def cut_thick(mask, width_m):
    """Remove only the parts of a BEV line mask wider than about width_m [m]; thin parts stay.

    An opening with a disc of that diameter keeps what a 2 cm line cannot hold (shadow bands,
    dark blobs); those parts, grown by one cell, are cut out. Unlike remove_wide() a line crossed
    by a shadow band keeps its thin pieces on both sides. width_m <= 0 returns the mask unchanged.
    Harsh-light Isaac replays (stripe shadows): final map precision 0.457 -> 0.564, coverage
    0.984 -> 0.975; normal random light: precision 0.983 -> 0.990, coverage unchanged (3.5 cm)."""
    if width_m <= 0.0:
        return mask
    k = max(3, int(round(width_m / RES)) | 1)
    disc = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    wide = cv2.dilate(cv2.morphologyEx(mask, cv2.MORPH_OPEN, disc), np.ones((3, 3), np.uint8))
    return cv2.bitwise_and(mask, cv2.bitwise_not(wide))


def far_band_mask(gray, theta, x0, x1, margin_px=6, thresh_cap=125.0, line_img=None, thin=0.0):
    """Far range x0..x1 [m] from the FULL-resolution image (dual resolution).

    Far ground is a thin band of rows near the horizon (0.85-1.2 m = rows ~288-310 of 480);
    a line crossing the view there is ~1 px thick at 640x480 and vanishes at 320x240.
    Only that band is warped. Returns (BEV line, BEV valid) on the full BEV grid, 0/255,
    nonzero only for rows of x0..x1. line_img: a full-size 0/255 line image (learned detector,
    far_band.py) used instead of the threshold.
    """
    x1 = min(x1, X_FAR)
    line = np.zeros((BH, BW), np.uint8)
    valid = np.zeros((BH, BW), np.uint8)
    if x1 <= x0:
        return line, valid
    quad = [(x1, Y_HALF), (x1, -Y_HALF), (x0, -Y_HALF), (x0, Y_HALF)]
    src = np.float32([ground_to_image(x, y, theta) for x, y in quad])
    v0 = int(max(0, np.floor(min(src[0][1], src[1][1])) - margin_px))
    v1 = int(min(H, np.ceil(max(src[2][1], src[3][1])) + margin_px))
    if v1 - v0 < 2:
        return line, valid
    band = gray[v0:v1] if line_img is None else line_img[v0:v1]
    r0, r1 = int(round((X_FAR - x1) / RES)), min(BH, int(round((X_FAR - x0) / RES)))
    if r1 - r0 < 2:
        return line, valid
    dst = np.float32([[0, 0], [BW - 1, 0], [BW - 1, r1 - r0 - 1], [0, r1 - r0 - 1]])
    src[:, 1] -= v0
    m = cv2.getPerspectiveTransform(src, dst)
    vb = cv2.warpPerspective(np.full(band.shape, 255, np.uint8), m, (BW, r1 - r0), flags=cv2.INTER_NEAREST)
    vb = cv2.erode(vb, np.ones((3, 7), np.uint8), borderValue=0)
    bb = cv2.warpPerspective(band, m, (BW, r1 - r0), flags=cv2.INTER_LINEAR)
    seen = vb > 0
    if not seen.any():
        return line, valid
    if line_img is not None:
        band_line = (bb > 127) & seen
        if thin > 0:
            band_line = thin_across(band_line, int(round(thin / RES)))
        line[r0:r1] = band_line.astype(np.uint8) * 255
    else:
        # threshold from the near ground (bottom of the image): the far band can hold the mat
        # edge, the floor beyond it and the horizon, which would pull a band median down
        t = min(thresh_cap, 0.62 * float(np.median(gray[int(H * 0.75):])))
        line[r0:r1] = ((bb < t) & seen).astype(np.uint8) * 255
    valid[r0:r1] = vb
    return line, valid


def thin_across(mask, max_run, keep=1):
    """Far rows are coarse (one image row ~2 cm of ground), so a line crossing the view comes out
    several cm thick along x. In every BEV column, runs no longer than max_run cells are cut to
    their centre (+-keep); longer runs are lines running away from the robot and stay."""
    out = mask.copy()
    m = mask.astype(np.int8)
    pad = np.zeros((1, m.shape[1]), np.int8)
    d = np.diff(np.vstack([pad, m, pad]), axis=0)
    for c in np.nonzero(m.any(0))[0]:
        starts = np.nonzero(d[:, c] == 1)[0]
        ends = np.nonzero(d[:, c] == -1)[0]
        for s, e in zip(starts, ends):
            if e - s <= max_run:
                mid = (s + e - 1) // 2
                out[s:e, c] = False
                out[max(s, mid - keep):min(e, mid + keep + 1), c] = True
    return out
