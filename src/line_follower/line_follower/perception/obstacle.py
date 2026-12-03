"""Obstacle detection from the camera alone: anything on the mat that is neither mat nor a thin line.

The mat is one even colour; a line is a 2 cm dark stripe. A box (any colour, 11-19 cm) shows up in
the BEV as a large blob that differs from the mat colour. Steps (BEV grid, same as the line mask):

1. warp the colour image to the BEV (5 mm cells) and convert to Lab
2. mat colour = median of the seen cells; a cell is 'not mat' when its Lab distance exceeds
   obstacle.delta_e (shadows of the box count as well, which only makes the box a bit larger)
3. remove the line: open the 'not mat' mask with a disc wider than the line (obstacle.open_cells)
4. keep blobs larger than obstacle.min_area_m2
5. a box stands up: its faces stretch along the view ray in the BEV (median radial extent of the blob
   >= obstacle.min_radial_m); a far line blurred across the ray does not. Then in the BEV its faces are stretched away from the camera. Its footprint starts at
   the blob's nearest cells (the ground contact) and is at most obstacle.depth_m deep behind them.

Returns (obstacle, occluded): BEV masks. 'obstacle' is the estimated footprint; 'occluded' is every
cell covered by the blob (box faces and what they hide), where the line mask is not to be trusted
and the map must not record 'no line here'.
"""
import math

import cv2
import numpy as np

from .. import vision


def detect(bgr, valid, theta, x_max, delta_e=28.0, open_cells=7, min_area_m2=0.004, depth_m=0.20,
           ang_bins=160, grow_cells=4, min_radial_m=0.15):
    bev, _ = vision.bev_warp(bgr, theta, x_max)
    seen = valid > 0
    if seen.sum() < 500:
        z = np.zeros(valid.shape, np.uint8)
        return z, z.copy(), []
    lab = cv2.cvtColor(bev, cv2.COLOR_BGR2LAB).astype(np.float32)
    mat = np.median(lab[seen], axis=0)
    d = np.sqrt(((lab - mat) ** 2).sum(axis=2))
    notmat = ((d > delta_e) & seen).astype(np.uint8)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_cells, open_cells))
    notmat = cv2.morphologyEx(notmat, cv2.MORPH_OPEN, k)
    n, lab_img, stats, _ = cv2.connectedComponentsWithStats(notmat, 8)
    min_cells = min_area_m2 / (vision.RES * vision.RES)
    rows, cols = np.mgrid[0:valid.shape[0], 0:valid.shape[1]]
    xr, yr = vision.bev_to_robot(cols + 0.5, rows + 0.5)
    r = np.hypot(xr - vision.CAM_X, yr)
    ang = np.arctan2(yr, xr - vision.CAM_X)
    abin = np.clip(((ang + math.pi / 2) / math.pi * ang_bins).astype(np.int32), 0, ang_bins - 1)
    obstacle = np.zeros(valid.shape, np.uint8)
    occluded = np.zeros(valid.shape, np.uint8)
    boxes = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] < min_cells:
            continue
        m = lab_img == i
        # a box stands up: its faces stretch along the view ray (a box taller than the camera reaches
        # the end of the view). A far line blurred to a few cm across the ray does not.
        lo = np.full(ang_bins, np.inf)
        hi = np.full(ang_bins, -np.inf)
        np.minimum.at(lo, abin[m], r[m])
        np.maximum.at(hi, abin[m], r[m])
        tall = np.isfinite(lo) & (hi - lo >= min_radial_m)
        m &= tall[abin]                 # keep the view directions where it stands up (drops a line
        if m.sum() < min_cells:         # merged into the blob, e.g. one the box stands on)
            continue
        occluded[m] = 255
        # nearest range per view direction = ground contact; footprint = contact .. contact + depth
        near = np.full(ang_bins, np.inf)
        np.minimum.at(near, abin[m], r[m])
        rn = near[abin]
        fp = m & (r <= rn + depth_m)
        obstacle[fp] = 255
        xs, ys = xr[fp], yr[fp]
        boxes.append(dict(x=float(xs.mean()), y=float(ys.mean()), near=float(np.min(r[m])),
                          width=float(ys.max() - ys.min()), cells=int(m.sum())))
    # what the blob hides from the camera: every cell behind it along the view ray (to the BEV end).
    # Grown first: a box's vertical edges project as thin radial streaks just outside the blob
    if boxes and grow_cells > 0:
        occluded = cv2.dilate(occluded, cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * grow_cells + 1, 2 * grow_cells + 1)))
    if boxes:
        far_hidden = np.zeros(ang_bins, bool)
        near_all = np.full(ang_bins, np.inf)
        oc = occluded > 0
        np.minimum.at(near_all, abin[oc], r[oc])
        far_hidden = np.isfinite(near_all)
        hidden = far_hidden[abin] & (r >= near_all[abin])
        occluded[hidden & seen] = 255
    return obstacle, occluded, boxes
