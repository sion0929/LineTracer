#!/usr/bin/env python3
"""path_map prototype: the raw perception map (LineMap.grid) refined and bridged, rebuilt from the
WHOLE raw map every frame (anything perceived, however far, enters at once).

1. drop pieces shorter than MIN_LEN (specks, far flickers that passed the 3-frame check)
2. thin to a 1-cell centre line (Zhang-Suen, numpy only - no ximgproc / skimage needed)
3. bridge: join two line ends closer than GAP whose directions both point at each other
   (within ANGLE) - the 10-11 cm gaps of the first right-angle corner, a line cut by the view edge

Returns (centre, bridges): bool arrays of the window; bridges = the interpolated cells.
"""
import math

import cv2
import numpy as np
from scipy.spatial import cKDTree

from line_follower.line_map import RES

MIN_LEN = 0.03       # m
GAP = 0.12           # m: longest gap bridged
ANGLE = 35.0         # deg: both end directions within this of the bridge
DIR_R = 8            # cells: end direction from the skeleton within this radius


def thin(b):
    """Zhang-Suen thinning of a bool image (lines a few cells wide converge in a few passes)."""
    img = np.pad(b.astype(np.uint8), 1)
    while True:
        changed = False
        for step in (0, 1):
            p2, p3, p4 = img[:-2, 1:-1], img[:-2, 2:], img[1:-1, 2:]
            p5, p6, p7 = img[2:, 2:], img[2:, 1:-1], img[2:, :-2]
            p8, p9 = img[1:-1, :-2], img[:-2, :-2]
            c = img[1:-1, 1:-1]
            nb = [p2, p3, p4, p5, p6, p7, p8, p9]
            n = sum(x.astype(np.int16) for x in nb)
            seq = nb + [p2]
            a = sum(((seq[i] == 0) & (seq[i + 1] == 1)).astype(np.int16) for i in range(8))
            if step == 0:
                m = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                m = (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            rm = (c == 1) & (n >= 2) & (n <= 6) & (a == 1) & m
            if rm.any():
                img[1:-1, 1:-1][rm] = 0
                changed = True
        if not changed:
            return img[1:-1, 1:-1] > 0


def build(raw):
    """raw: bool line map window -> (centre line, bridge cells), both bool, same shape."""
    if not raw.any():
        return raw.copy(), np.zeros_like(raw)
    n, lab, st, _ = cv2.connectedComponentsWithStats(raw.astype(np.uint8), connectivity=8)
    span = np.hypot(st[:, cv2.CC_STAT_WIDTH], st[:, cv2.CC_STAT_HEIGHT]) * RES
    keep = np.zeros(n, bool)
    keep[1:] = span[1:] >= MIN_LEN
    clean = keep[lab]
    sk = thin(clean)
    k = np.ones((3, 3), np.uint8)
    nbr = cv2.filter2D(sk.astype(np.uint8), -1, k, borderType=cv2.BORDER_CONSTANT) - sk
    ends = np.argwhere(sk & (nbr == 1))
    bridges = np.zeros(raw.shape, np.uint8)
    if len(ends) < 2:
        return sk, bridges > 0
    pts = np.argwhere(sk)
    tree = cKDTree(pts)
    dirs = []
    for e in ends:
        near = pts[tree.query_ball_point(e, DIR_R)]
        v = e - near.mean(axis=0)
        nv = np.hypot(*v)
        dirs.append(v / nv if nv > 0.5 else np.zeros(2))
    dirs = np.array(dirs)
    cosa = math.cos(math.radians(ANGLE))
    used = set()
    et = cKDTree(ends)
    # thinning shortens each end by 2-3 cells: allow for it so a GAP-wide gap in the raw map is bridged
    pairs = sorted(((np.hypot(*(ends[i] - ends[j])), i, j) for i, j in et.query_pairs(GAP / RES + 5)))
    lab_sk = lab                                     # component of each end (from the cleaned raw map)
    for d, i, j in pairs:
        if i in used or j in used or d < 2:
            continue
        v = (ends[j] - ends[i]) / d
        if dirs[i] @ v < cosa or dirs[j] @ (-v) < cosa:
            continue
        if lab_sk[tuple(ends[i])] == lab_sk[tuple(ends[j])] and d < 6:
            continue                                 # a ragged end of the same piece
        cv2.line(bridges, (int(ends[i][1]), int(ends[i][0])), (int(ends[j][1]), int(ends[j][0])), 1, 1)
        used.update((i, j))
    return sk, (bridges > 0) & ~sk
