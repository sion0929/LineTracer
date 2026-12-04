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
