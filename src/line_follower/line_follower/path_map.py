"""path_map: the raw perception map (LineMap.grid) cleaned and bridged, rebuilt from the
WHOLE raw map every frame (anything perceived, however far, enters at once).

path_map NEVER loses raw line other than specks:
1. clean: drop pieces whose extent is shorter than MIN_LEN, unless they touch/sit beside (<= KEEP_R) a longer
   piece or a bridge - the cleaned raw cells are kept as they are (no thinning of the line itself)
2. bridge: join two line ends closer than GAP whose directions both point at each other (within ANGLE) -
   the 10-11 cm gaps of the first right-angle corner, a line cut by the view edge
3. path_map line = cleaned raw + bridge cells.  The 1-cell centre line (Zhang-Suen, ends restored to the
   cleaned extent) is an extra output for planning.

build(raw, seen=None, near=None) -> PathMap(line, centre, bridges, state, near)
  state per cell: UNKNOWN 0 (never seen), EMPTY 1 (seen, no line), LINE 2 (confirmed line), BRIDGE 3
  near   per line cell: nearest distance (m) the cell was seen as line from (NEVER where unknown/bridged);
         measured: seen within 0.5 m -> 0.989 precise even once, seen only beyond 0.8 m -> 0.17-0.49.
"""
import math
from typing import NamedTuple

import cv2
import numpy as np

from . import vision

RES = vision.RES

MIN_LEN = 0.008      # m: pieces shorter than this (a single cell) are specks ...
KEEP_R = 0.03        # m: ... unless a longer piece is this close
GAP = 0.12           # m: longest gap bridged
ANGLE = 35.0         # deg: both end directions within this of the bridge
DIR_R = 8            # cells: end direction from the centre line within this radius
NEVER = 9.0

UNKNOWN, EMPTY, LINE, BRIDGE = 0, 1, 2, 3


class PathMap(NamedTuple):
    line: np.ndarray      # bool: cleaned raw + bridges (what to plan on)
    centre: np.ndarray    # bool: 1-cell centre line (bridges not included)
    bridges: np.ndarray   # bool: interpolated cells
    state: np.ndarray     # uint8: UNKNOWN / EMPTY / LINE / BRIDGE
    near: np.ndarray      # float32 m: nearest sighting distance (NEVER if unknown)


def thin(b):
    """Zhang-Suen thinning of a bool image, restricted to the bounding box of the lines."""
    ys, xs = np.nonzero(b)
    if not len(ys):
        return b.copy()
    y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    out = np.zeros_like(b)
    out[y0:y1, x0:x1] = _thin(b[y0:y1, x0:x1])
    return out


def _lut():
    """Zhang-Suen removal tables: bit k of the code = neighbour P(k+2) (P2 north, clockwise)."""
    luts = []
    for step in (0, 1):
        t = np.zeros(256, bool)
        for code in range(256):
            nb = [(code >> k) & 1 for k in range(8)]
            p2, p3, p4, p5, p6, p7, p8, p9 = nb
            n = sum(nb)
            seq = nb + [p2]
            a = sum(1 for i in range(8) if seq[i] == 0 and seq[i + 1] == 1)
            if step == 0:
                m = (p2 * p4 * p6 == 0) and (p4 * p6 * p8 == 0)
            else:
                m = (p2 * p4 * p8 == 0) and (p2 * p6 * p8 == 0)
            t[code] = 2 <= n <= 6 and a == 1 and m
        luts.append(t)
    return luts


_LUT = _lut()
_KERN = np.array([[1 << 7, 1 << 0, 1 << 1],
                  [1 << 6, 0, 1 << 2],
                  [1 << 5, 1 << 4, 1 << 3]], np.float32)     # P9 P2 P3 / P8 . P4 / P7 P6 P5


def _thin(b):
    img = np.pad(b.astype(np.uint8), 1)
    while True:
        changed = False
        for step in (0, 1):
            code = cv2.filter2D(img, -1, _KERN, borderType=cv2.BORDER_CONSTANT)
            rm = _LUT[step][code] & (img > 0)
            if rm.any():
                img[rm] = 0
                changed = True
        if not changed:
            return img[1:-1, 1:-1] > 0


def clean(raw):
    """Drop specks (extent < MIN_LEN) that are not within KEEP_R of a longer piece. -> (clean, labels)."""
    n, lab, st, _ = cv2.connectedComponentsWithStats(raw.astype(np.uint8), connectivity=8)
    span = np.hypot(st[:, cv2.CC_STAT_WIDTH], st[:, cv2.CC_STAT_HEIGHT]) * RES
    long_ = np.zeros(n, bool)
    long_[1:] = span[1:] >= MIN_LEN
    keep = long_.copy()
    short = np.nonzero(~long_[1:])[0] + 1
    if len(short) and long_.any():
        r = int(round(KEEP_R / RES))
        near_long = cv2.dilate(long_[lab].astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1,) * 2)) > 0
        touch = np.unique(lab[near_long & (lab > 0)])
        keep[touch] = True
    return keep[lab], lab


def _extend_ends(sk, cl, ends, dirs, reach=6):
    """Thinning eats the end of a line: walk each end outwards while the cleaned raw still has cells."""
    h, w = sk.shape
    out = sk.copy()
    for e, d in zip(ends, dirs):
        if not d.any():
            continue
        for s in range(1, reach + 1):
            y, x = int(round(e[0] + d[0] * s)), int(round(e[1] + d[1] * s))
            if not (0 <= y < h and 0 <= x < w) or not cl[y, x]:
                break
            out[y, x] = True
    return out


def _end_dirs(sk, ends):
    # numpy only (no scipy: the CI image and the Jetson need not have it)
    h, w = sk.shape
    r = int(DIR_R)
    dirs = []
    for e in ends:
        y0, y1, x0, x1 = max(0, e[0] - r), min(h, e[0] + r + 1), max(0, e[1] - r), min(w, e[1] + r + 1)
        near = np.argwhere(sk[y0:y1, x0:x1]) + (y0, x0)
        near = near[np.hypot(*(near - e).T) <= DIR_R]
        v = e - near.mean(axis=0)
        nv = np.hypot(*v)
        dirs.append(v / nv if nv > 0.5 else np.zeros(2))
    return np.array(dirs)


def _ends(sk):
    k = np.ones((3, 3), np.uint8)
    nbr = cv2.filter2D(sk.astype(np.uint8), -1, k, borderType=cv2.BORDER_CONSTANT) - sk
    return np.argwhere(sk & (nbr == 1))


def build(raw, seen=None, near=None, open_edges=False):
    """raw: bool line map window (+ optional seen bool layer, near float distance layer) -> PathMap.
    open_edges: the window is a cut-out of a bigger map, so a line end on its border is a cut, not a
    real end: such ends are never bridged."""
    shape = raw.shape
    if near is None:
        near = np.full(shape, NEVER, np.float32)
    if not raw.any():
        z = np.zeros(shape, bool)
        return PathMap(z, z.copy(), z.copy(), _state(raw, seen, z, z), np.full(shape, NEVER, np.float32))
    cl, lab = clean(raw)
    sk = thin(cl)
    ends = _ends(sk)
    if open_edges and len(ends):
        h, w = shape
        inside = (ends[:, 0] > 1) & (ends[:, 1] > 1) & (ends[:, 0] < h - 2) & (ends[:, 1] < w - 2)
        ends = ends[inside]
    bridges = np.zeros(shape, np.uint8)
    if len(ends) >= 2:
        dirs = _end_dirs(sk, ends)
        sk = _extend_ends(sk, cl, ends, dirs)
        cosa = math.cos(math.radians(ANGLE))
        used = set()
        # an end of the cleaned raw can lie a few cells beyond the thinned end: allow for it
        dd = np.hypot(*(ends[:, None, :] - ends[None, :, :]).transpose(2, 0, 1))
        ii, jj = np.nonzero(np.triu(dd <= GAP / RES + 5, 1))
        pairs = sorted(zip(dd[ii, jj], ii.tolist(), jj.tolist()))
        for d, i, j in pairs:
            if i in used or j in used or d < 2:
                continue
            v = (ends[j] - ends[i]) / d
            if dirs[i] @ v < cosa or dirs[j] @ (-v) < cosa:
                continue
            if lab[tuple(ends[i])] == lab[tuple(ends[j])] and d < 6:
                continue                              # a ragged end of the same piece
            cv2.line(bridges, (int(ends[i][1]), int(ends[i][0])), (int(ends[j][1]), int(ends[j][0])), 1, 1)
            used.update((i, j))
    br = (bridges > 0) & ~cl
    line = cl | br
    nr = np.where(cl, near, NEVER).astype(np.float32)
    return PathMap(line, sk, br, _state(raw, seen, cl, br), nr)


def _state(raw, seen, cl, br):
    st = np.full(raw.shape, UNKNOWN, np.uint8)
    if seen is not None:
        st[seen] = EMPTY
    st[raw | cl] = LINE
    st[cl] = LINE
    st[br] = BRIDGE
    return st
