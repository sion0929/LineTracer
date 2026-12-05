"""Real-board noise filters for the rule mask (all opt-in, off by default).

Ported unchanged from the real-bag study (W3, 2026-12-04):
- component_filter: drop short / round / too-thick connected fragments (rule.comp_filter)
- board_keep + component_board_filter: keep only components mostly on the bright wood
  board (rule.board_mask). A tape that runs off the board edge keeps >= 25 % of its cells
  on the eroded board and survives whole; blobs on the floor / people / laptops go.
"""
import math

import cv2
import numpy as np

from .. import vision


def component_filter(mask, min_span_cells=9, min_area=14, min_elong=1.6,
                     max_width_m=0.05, curve_span=24):
    """Remove short / round / too-thick connected fragments from a BEV line mask.

    span: length of the component along its principal axis [cells]; elongation = span /
    mean thickness (area / span). Long components are kept even when curved (corners).
    """
    binary = (mask > 0).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    if n <= 1:
        return np.zeros_like(mask)
    out = np.zeros_like(mask)
    max_t = max_width_m / vision.RES
    for k in range(1, n):
        area = int(stats[k, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        ys, xs = np.nonzero(lab == k)
        if len(xs) < 3:
            continue
        cov = np.cov(np.vstack([xs.astype(np.float32), ys.astype(np.float32)]))
        ev, _ = np.linalg.eigh(cov)
        span = 4.0 * math.sqrt(max(ev[-1], 1e-6)) + 1.0
        thick = area / max(span, 1.0)
        elong = span / max(thick, 1e-3)
        if thick > max_t:
            continue
        if span < min_span_cells or (elong < min_elong and span < curve_span):
            continue
        out[lab == k] = 255
    return out


def board_keep(bev_bgr, valid, margin_cm=2.5, h=(8, 45), s=(10, 130), v_min=90, min_cov=0.25):
    """0/255 board-area mask (warm bright wood) minus a margin_cm rim; all-valid when the
    board covers less than min_cov of the seen cells (board not in view)."""
    hsv = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HSV)
    H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    board = (H >= h[0]) & (H <= h[1]) & (S >= s[0]) & (S <= s[1]) & (V >= v_min)
    seen = valid > 0
    if not seen.any():
        return np.zeros_like(valid), 0.0
    cov = float(board[seen].mean())
    if cov < min_cov:
        return seen.astype(np.uint8) * 255, cov
    # local background = median colour of an 11-cell neighbourhood: the 4-cell tape and
    # 1-2 cell seams do not move it, so a line cell on the board still reads as board
    hm = cv2.cvtColor(cv2.medianBlur(bev_bgr, 11), cv2.COLOR_BGR2HSV)
    keep = ((hm[:, :, 0] >= h[0]) & (hm[:, :, 0] <= h[1]) & (hm[:, :, 1] >= s[0])
            & (hm[:, :, 1] <= s[1]) & (hm[:, :, 2] >= v_min))
    if margin_cm > 0:
        m = max(1, int(round((margin_cm / 100.0) / vision.RES)))
        near = cv2.dilate((~keep).astype(np.uint8), np.ones((2 * m + 1, 2 * m + 1), np.uint8)) > 0
        keep = keep & ~near
    return (keep & seen).astype(np.uint8) * 255, cov


def component_board_filter(mask, keep, min_inside=0.25):
    """Keep whole components with at least min_inside of their cells on the board."""
    binary = (mask > 0).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    out = np.zeros_like(mask)
    inside = keep > 0
    for k in range(1, n):
        a = int(stats[k, cv2.CC_STAT_AREA])
        if a == 0:
            continue
        m = lab == k
        if float((m & inside).sum()) / a >= min_inside:
            out[m] = 255
    return out


# ---- exact fast paths (perception dev 2026-12-06): same output masks, less work ----------------------------
# component_filter / component_board_filter painted every component with a full-image `lab == k` scan, and
# board_keep median-filtered the whole colour BEV although component_board_filter only reads it at line cells.
# The functions below give bit-identical masks (verified on recorded frames, perception/bench).

def component_filter_fast(mask, min_span_cells=9, min_area=14, min_elong=1.6,
                          max_width_m=0.05, curve_span=24, _tol=1e-6, return_labels=False):
    """component_filter with the same decisions: per-label moments by bincount (centred second moments, float64)
    give span / thickness for every component at once; a component whose metric lies within _tol (relative) of a
    threshold is decided again with the original per-component arithmetic (np.cov + eigh on the same coordinate
    arrays), so rounding differences cannot flip a decision. Paint by lookup table.
    Labels come from connectedComponents (no stats: area = per-label count; withStats costs ~6x in OpenCV 4.6).
    return_labels: also return the label image, which board_filter_fast can reuse (the kept components are
    whole components of this mask, so their labels are the components of the output)."""
    binary = (mask > 0).astype(np.uint8)
    n, lab = cv2.connectedComponents(binary, connectivity=8)
    if n <= 1:
        return (np.zeros_like(mask), None) if return_labels else np.zeros_like(mask)
    ys, xs = np.nonzero(binary)
    lb = lab[ys, xs]
    xf, yf = xs.astype(np.float64), ys.astype(np.float64)
    cnt = np.bincount(lb, minlength=n).astype(np.float64)
    c1 = np.maximum(cnt, 1.0)
    mx, my = np.bincount(lb, xf, n) / c1, np.bincount(lb, yf, n) / c1
    dx, dy = xf - mx[lb], yf - my[lb]
    d = np.maximum(cnt - 1.0, 1.0)
    vxx, vyy, vxy = np.bincount(lb, dx * dx, n) / d, np.bincount(lb, dy * dy, n) / d, np.bincount(lb, dx * dy, n) / d
    half = 0.5 * (vxx + vyy)
    ev = half + np.sqrt(np.maximum(half * half - (vxx * vyy - vxy * vxy), 0.0))
    span = 4.0 * np.sqrt(np.maximum(ev, 1e-6)) + 1.0
    area = cnt
    thick = area / np.maximum(span, 1.0)
    elong = span / np.maximum(thick, 1e-3)
    max_t = max_width_m / vision.RES
    keep = (area >= min_area) & (cnt >= 3) & ~(thick > max_t) & ~(
        (span < min_span_cells) | ((elong < min_elong) & (span < curve_span)))
    keep[0] = False

    def near(a, t):
        return np.abs(a - t) <= _tol * max(abs(t), 1.0)
    border = (area >= min_area) & (cnt >= 3) & (near(thick, max_t) | near(span, min_span_cells)
                                                 | near(elong, min_elong) | near(span, curve_span))
    border[0] = False
    if border.any():
        order = np.argsort(lb, kind='stable')
        lbs, xss, yss = lb[order], xs[order], ys[order]
        cuts = np.searchsorted(lbs, np.arange(n + 1))
        for k in np.flatnonzero(border):
            a, b = cuts[k], cuts[k + 1]
            cov = np.cov(np.vstack([xss[a:b].astype(np.float32), yss[a:b].astype(np.float32)]))
            e_, _ = np.linalg.eigh(cov)
            sp = 4.0 * math.sqrt(max(e_[-1], 1e-6)) + 1.0
            th = float(area[k]) / max(sp, 1.0)
            el = sp / max(th, 1e-3)
            keep[k] = not (th > max_t) and not (sp < min_span_cells or (el < min_elong and sp < curve_span))
    lut = np.where(keep, 255, 0).astype(mask.dtype)
    return (lut[lab], (n, lab)) if return_labels else lut[lab]


def component_board_filter_fast(mask, keep, min_inside=0.25):
    """component_board_filter with one bincount instead of a full-image scan per component."""
    binary = (mask > 0).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    if n <= 1:
        return np.zeros_like(mask)
    inside = np.bincount(lab[(keep > 0) & (binary > 0)], minlength=n)
    lut = np.zeros(n, mask.dtype)
    for k in range(1, n):
        a = int(stats[k, cv2.CC_STAT_AREA])
        if a and float(inside[k]) / a >= min_inside:
            lut[k] = 255
    return lut[lab]


def _hsv_in(hsv, h, s, v_min):
    return ((hsv[:, :, 0] >= h[0]) & (hsv[:, :, 0] <= h[1]) & (hsv[:, :, 1] >= s[0])
            & (hsv[:, :, 1] <= s[1]) & (hsv[:, :, 2] >= v_min))


def board_filter_fast(mask, bev_bgr, valid, margin_cm=2.5, min_inside=0.25, h=(8, 45), s=(10, 130), v_min=90,
                      min_cov=0.25, ksize=11, labels=None):
    """component_board_filter(mask, board_keep(bev_bgr, valid, margin_cm, ...)[0], min_inside) without the
    whole-BEV median.

    keep at a line cell depends on the 11-cell median of the colour BEV within the margin rim (m cells) around it,
    i.e. on the BEV within m + ksize // 2 cells. Each component is evaluated on its bounding box grown by that much:
    the median there equals the full-image median at every cell the component reads (a crop edge that is not the
    image edge is at least ksize // 2 cells away from them; one that is the image edge has the same replicated
    border). When the boxes cover more than the BEV itself the whole-BEV median is used once instead.
    labels: (n, label image) from component_filter_fast(return_labels=True) on the mask this one came from; its
    components are whole components of that mask, so the same labels name them (no second labelling).
    Range tests by cv2.inRange (same inclusive bounds), coverage by counts (the same float as the mean)."""
    if labels is None:
        n, lab = cv2.connectedComponents((mask > 0).astype(np.uint8), connectivity=8)
    else:
        n, lab = labels
    if n <= 1:
        return np.zeros_like(mask)
    ys, xs = np.nonzero(mask)
    if len(ys) == 0:
        return np.zeros_like(mask)
    lb = lab[ys, xs]
    cnt = np.bincount(lb, minlength=n)
    ks = np.flatnonzero(cnt)
    ks = ks[ks > 0]
    seen = valid > 0
    n_seen = int(np.count_nonzero(seen))
    if n_seen == 0:
        # board_keep: nothing seen -> empty keep, every component has 0 cells inside and stays only when
        # min_inside <= 0 (as component_board_filter)
        lut = np.zeros(n, mask.dtype)
        if not min_inside > 0.0:
            lut[ks] = 255
        return lut[lab]
    lo, hi = (int(h[0]), int(s[0]), int(v_min)), (int(h[1]), int(s[1]), 255)
    hsv = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HSV)
    cov = int(np.count_nonzero((cv2.inRange(hsv, lo, hi) > 0) & seen)) / n_seen
    lut = np.zeros(n, mask.dtype)
    if cov < min_cov:
        inside = np.bincount(lb[seen[ys, xs]], minlength=n)
    else:
        m = max(1, int(round((margin_cm / 100.0) / vision.RES))) if margin_cm > 0 else 0
        g = m + ksize // 2
        H_, W_ = mask.shape
        # per-component bounding boxes from the coordinates (rows come sorted from np.nonzero)
        order = np.argsort(lb, kind='stable')
        lbs, yss, xss = lb[order], ys[order], xs[order]
        cuts = np.searchsorted(lbs, ks)
        top, bot = yss[cuts], yss[np.r_[cuts[1:], len(lbs)] - 1]
        left, right = np.minimum.reduceat(xss, cuts), np.maximum.reduceat(xss, cuts)
        boxes, area = [], 0
        for k, y, yb, x, xr in zip(ks, top, bot, left, right):
            y0, y1, x0, x1 = max(0, int(y) - g), min(H_, int(yb) + 1 + g), max(0, int(x) - g), min(W_, int(xr) + 1 + g)
            boxes.append((int(k), y0, y1, x0, x1))
            area += (y1 - y0) * (x1 - x0)
        if area >= H_ * W_:
            keep, _ = board_keep(bev_bgr, valid, margin_cm, h, s, v_min, min_cov)
            inside = np.bincount(lb[keep[ys, xs] > 0], minlength=n)
        else:
            inside = np.zeros(n, np.int64)
            kern = np.ones((2 * m + 1, 2 * m + 1), np.uint8) if m else None
            for k, y0, y1, x0, x1 in boxes:
                hm = cv2.cvtColor(cv2.medianBlur(np.ascontiguousarray(bev_bgr[y0:y1, x0:x1]), ksize), cv2.COLOR_BGR2HSV)
                kp = cv2.inRange(hm, lo, hi) > 0
                if kern is not None:
                    kp = kp & ~(cv2.dilate((~kp).astype(np.uint8), kern) > 0)
                sub = lab[y0:y1, x0:x1] == k
                inside[k] = int((sub & kp & seen[y0:y1, x0:x1]).sum())
    for k in ks:
        a = int(cnt[k])
        if a and float(inside[k]) / a >= min_inside:
            lut[k] = 255
    return lut[lab]
