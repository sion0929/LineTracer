"""Clean and bridge a raw perception map window, including the context around a tile.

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

_DIR_Y, _DIR_X = np.nonzero(np.fromfunction(
    lambda y, x: (y - DIR_R) ** 2 + (x - DIR_R) ** 2 <= DIR_R ** 2, (2 * DIR_R + 1,) * 2))
_DIR_Y -= DIR_R
_DIR_X -= DIR_R

# Reuse endpoint index pairs for the common small sets.
_SMALL_PAIRS = tuple(np.triu_indices(n, 1) for n in range(17))

_KEEP_CELLS = int(round(KEEP_R / RES))
_KEEP_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * _KEEP_CELLS + 1,) * 2)


class PathMap(NamedTuple):
    line: np.ndarray      # bool: cleaned raw + bridges (what to plan on)
    centre: np.ndarray    # bool: 1-cell centre line (bridges not included)
    bridges: np.ndarray   # bool: interpolated cells
    state: np.ndarray     # uint8: UNKNOWN / EMPTY / LINE / BRIDGE
    near: np.ndarray      # float32 m: nearest sighting distance (NEVER if unknown)


def thin(b):
    """Zhang-Suen thinning of a bool image, restricted to the bounding box of the lines."""
    x, y, w, h = cv2.boundingRect(b.view(np.uint8))
    out = np.zeros_like(b)
    if w:
        out[y:y + h, x:x + w] = _thin(b[y:y + h, x:x + w])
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
_CV_LUT = tuple(lut.astype(np.uint8) for lut in _LUT)
_KERN = np.array([[1 << 7, 1 << 0, 1 << 1],
                  [1 << 6, 0, 1 << 2],
                  [1 << 5, 1 << 4, 1 << 3]], np.float32)     # P9 P2 P3 / P8 . P4 / P7 P6 P5


def _thin(b):
    """Apply the same parallel Zhang-Suen passes with 8-bit OpenCV operations."""
    img = b.astype(np.uint8, order="C")
    code = np.empty_like(img)
    remove = np.empty_like(img)
    remaining = cv2.countNonZero(img)
    while True:
        for lut in _CV_LUT:
            cv2.filter2D(img, -1, _KERN, dst=code, borderType=cv2.BORDER_CONSTANT)
            cv2.LUT(code, lut, dst=remove)
            # Saturating subtraction leaves the background at zero.
            cv2.subtract(img, remove, dst=img)
        count = cv2.countNonZero(img)
        if count == remaining:
            return img.view(bool)
        remaining = count


def _thin_dense(b):
    img = np.pad(b.astype(np.uint8), 1)
    while True:
        changed = False
        for step in (0, 1):
            code = (
                (img[:-2, 1:-1] << 0) | (img[:-2, 2:] << 1) | (img[1:-1, 2:] << 2) | (img[2:, 2:] << 3)
                | (img[2:, 1:-1] << 4) | (img[2:, :-2] << 5) | (img[1:-1, :-2] << 6) | (img[:-2, :-2] << 7)
            )
            rm = _LUT[step][code] & (img[1:-1, 1:-1] > 0)
            if rm.any():
                img[1:-1, 1:-1][rm] = 0
                changed = True
        if not changed:
            return img[1:-1, 1:-1] > 0


def _components(raw):
    n, lab, st, _ = cv2.connectedComponentsWithStats(raw.astype(np.uint8), connectivity=8)
    span = np.hypot(st[:, cv2.CC_STAT_WIDTH], st[:, cv2.CC_STAT_HEIGHT]) * RES
    return n, lab, span


def clean(raw):
    """Drop specks (extent < MIN_LEN) that are not within KEEP_R of a longer piece. -> (clean, labels)."""
    n, lab, span = _components(raw)
    long_ = np.zeros(n, bool)
    long_[1:] = span[1:] >= MIN_LEN
    keep = long_.copy()
    short = np.nonzero(~long_[1:])[0] + 1
    if len(short) and long_.any():
        near_long = cv2.dilate(long_[lab].astype(np.uint8), _KEEP_KERNEL) > 0
        touch = np.unique(lab[near_long & (lab > 0)])
        keep[touch] = True
    return keep[lab], lab


def _clean_tile(raw):
    """Fast default clean for tiles, which only need component labels for short bridges."""
    # At map resolution a singleton is shorter than MIN_LEN, and any two
    # 8-connected cells have a bounding box at least MIN_LEN across its diagonal.
    assert math.sqrt(2) * RES < MIN_LEN <= math.sqrt(5) * RES
    if raw.size == 1:
        return np.zeros_like(raw)
    pixels = raw.view(np.uint8)
    neighbours = cv2.boxFilter(pixels, -1, (3, 3), normalize=False, borderType=cv2.BORDER_CONSTANT)
    isolated = raw & (neighbours == 1)
    if not isolated.any():
        return raw
    core = cv2.compare(neighbours, 1, cv2.CMP_GT)
    cv2.bitwise_and(core, pixels, dst=core)
    return raw & cv2.dilate(core, _KEEP_KERNEL).view(bool)


def clean_with_conf(raw, conf):
    """Clean raw while never dropping a piece that is long enough, seen from near/mid range
    (conf >= 185), or within 6 cm of such a core. Only isolated far, sub-2.5 cm specks go."""
    n, lab, span = _components(raw)
    max_c = np.zeros(n, np.uint8)
    np.maximum.at(max_c, lab[raw], conf[raw])
    core = np.zeros(n, bool)
    core[1:] = (span[1:] >= 0.025) | ((span[1:] >= MIN_LEN) & (max_c[1:] >= 185))
    keep = core.copy()
    cand = np.zeros(n, bool)
    cand[1:] = span[1:] >= MIN_LEN
    short = np.nonzero(~core[1:])[0] + 1
    if len(short) and core.any():
        r = int(round(0.06 / RES))
        near_core = cv2.dilate(core[lab].astype(np.uint8),
                               cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1,) * 2)) > 0
        touch = np.unique(lab[near_core & (lab > 0) & cand[lab]])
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


def _end_dirs(sk, ends, origin=(0, 0)):
    # Gather the same disk around each end, with false padding at the image edge.
    padded = np.pad(sk, DIR_R)
    y, x = ends.T
    row = y[:, None] + (DIR_R - origin[0]) + _DIR_Y
    col = x[:, None] + (DIR_R - origin[1]) + _DIR_X
    nearby = padded[row, col]
    counts = nearby.sum(axis=1)
    # Use absolute coordinate sums to preserve the rounding of the old means.
    sy = y * counts + nearby @ _DIR_Y
    sx = x * counts + nearby @ _DIR_X
    dy, dx = y - sy / counts, x - sx / counts
    lengths = np.hypot(dy, dx)
    return np.divide(np.column_stack((dy, dx)), lengths[:, None],
                     out=np.zeros(ends.shape), where=lengths[:, None] > 0.5)


def _ends(sk):
    pixels = sk.view(np.uint8)
    nbr = cv2.boxFilter(pixels, -1, (3, 3), normalize=False, borderType=cv2.BORDER_CONSTANT)
    ends = sk & (nbr == 2)
    return np.column_stack(np.divmod(np.flatnonzero(ends), sk.shape[1]))


def _interior_ends(ends, shape):
    h, w = shape
    y, x = ends.T
    return ends[(y > 1) & (x > 1) & (y < h - 2) & (x < w - 2)]


def build(raw, seen=None, near=None, open_edges=False, conf=None, near_prio=None):
    """raw: bool line map window (+ optional seen bool layer, near float distance layer) -> PathMap.
    open_edges: the window is a cut-out of a bigger map, so a line end on its border is a cut, not a
    real end: such ends are never bridged.  conf (uint8 observation confidence) enables the extended
    clean; seen + near_prio (>= 235 = seen empty from < 0.55 m) block bridges over known empty floor."""
    shape = raw.shape
    if near is None:
        near = np.full(shape, NEVER, np.float32)
    if not raw.any():
        z = np.zeros(shape, bool)
        return PathMap(z, z.copy(), z.copy(), _state(raw, seen, z, z), np.full(shape, NEVER, np.float32))
    if conf is not None and np.any(conf):
        cl, lab = clean_with_conf(raw, conf)
    else:
        cl, lab = clean(raw)
    sk = thin(cl)
    ends = _ends(sk)
    if open_edges:
        ends = _interior_ends(ends, shape)
    candidates, dirs = _bridge_candidates(cl, sk, ends, lab, extend_ends=True)
    if len(ends) >= 2:
        sk = _extend_ends(sk, cl, ends, dirs)
    br = _draw_bridges(cl, candidates, seen, near_prio)
    line = cl | br
    nr = np.where(cl, near, NEVER).astype(np.float32)
    return PathMap(line, sk, br, _state(raw, seen, cl, br), nr)


def build_tile(raw, seen, near_prio, inner=None):
    """Build the cleaned line and optional bridge mask for a tile and its halo.

    If inner is given, only that part of the returned masks is consumed.
    """
    x, y, w, h = cv2.boundingRect(raw.view(np.uint8))
    cl = np.zeros_like(raw)
    if not w:
        return cl, None
    if inner is not None:
        rows, cols = inner
        if y + h <= rows.start or y >= rows.stop or x + w <= cols.start or x >= cols.stop:
            return cl, None
    # All output line pixels and both endpoints of any bridge are inside this
    # box. Keep endpoint coordinates relative to the halo for border checks
    # and for the rounding of direction means and floor sample locations.
    box = np.s_[y:y + h, x:x + w]
    cl[box] = _clean_tile(raw[box])
    sk = _thin(cl[box])
    ends = _interior_ends(_ends(sk) + (y, x), raw.shape)
    candidates, _ = _bridge_candidates(cl, sk, ends, origin=(y, x))
    bridges = _draw_bridges(cl, candidates, seen, near_prio) if candidates else None
    return cl, bridges


def _bridge_candidates(cl, sk, ends, lab=None, *, extend_ends=False, origin=(0, 0)):
    """Filter and order endpoint pairs independently of the floor observations."""
    n = len(ends)
    if n < 2:
        return [], None
    ii, jj = _SMALL_PAIRS[n] if n < len(_SMALL_PAIRS) else np.triu_indices(n, 1)
    diff = ends[jj] - ends[ii]
    dist = np.hypot(diff[:, 0], diff[:, 1])
    # The end of the cleaned raw line can extend beyond the thinned end.
    close = (dist >= 2.0) & (dist <= GAP / RES + 5)
    ii, jj, diff, dist = ii[close], jj[close], diff[close], dist[close]
    if not len(ii) and not extend_ends:
        return [], None
    if extend_ends:
        dirs = _end_dirs(sk, ends, origin)
    else:
        paired = np.union1d(ii, jj)
        dirs = np.zeros(ends.shape)
        dirs[paired] = _end_dirs(sk, ends[paired], origin)
    cosa = math.cos(math.radians(ANGLE))
    candidates = []
    for d, i, j, v in zip(dist, ii, jj, diff / dist[:, None]):
        if dirs[i] @ v < cosa or dirs[j] @ (-v) < cosa:
            continue
        if d < 6:
            if lab is None:
                # Default cleaning removes only entire singleton components.
                # Removing them cannot change connectivity between endpoints.
                _, lab = cv2.connectedComponents(cl.view(np.uint8), connectivity=8)
            if lab[tuple(ends[i])] == lab[tuple(ends[j])]:
                continue
        candidates.append((d, i, j))
    return [(d, i, j, ends[i], ends[j]) for d, i, j in sorted(candidates)], dirs


def _draw_bridges(cl, candidates, seen, near_prio):
    bridges = np.zeros(cl.shape, np.uint8)
    if candidates:
        used = set()
        use_floor = seen is not None and near_prio is not None
        for d, i, j, start, end in candidates:
            if i in used or j in used:
                continue
            if use_floor:
                ts = np.linspace(0.25, 0.75, max(1, int(d) // 2))
                ys = (start[0] + ts * (end[0] - start[0])).astype(int)
                xs = (start[1] + ts * (end[1] - start[1])).astype(int)
                empty_near = (~cl[ys, xs]) & (seen[ys, xs] > 0) & (near_prio[ys, xs] >= 235)
                if empty_near.mean() > 0.5:
                    continue
            cv2.line(bridges, (int(start[1]), int(start[0])), (int(end[1]), int(end[0])), 1, 1)
            used.update((i, j))
    return bridges.view(bool) & ~cl


def _state(raw, seen, cl, br):
    st = np.full(raw.shape, UNKNOWN, np.uint8)
    if seen is not None:
        st[seen] = EMPTY
    st[raw | cl] = LINE
    st[cl] = LINE
    st[br] = BRIDGE
    return st
