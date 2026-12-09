"""Line map in the odom frame + line tracer.

Every camera frame is projected to the ground and written into a grid fixed to the
odom frame.  The camera cannot see the first 0.3 m in front of the robot, so the map
is what lets the robot follow a line that is already below / beside it.
"""
import math
import os
from functools import lru_cache
import numpy as np
import cv2

from . import vision
from .perception import noline_lut, p_line_lut

RES = vision.RES
SIZE = 2400                  # 12 m x 12 m
C0 = SIZE // 2
# window written per frame (covers the whole camera view; grows when LF_X_FAR extends the BEV)
PATCH = max(520, 2 * int(math.ceil(math.hypot(vision.X_FAR, vision.Y_HALF) / RES)) + 20)

_ANGLES = np.deg2rad(np.arange(-100, 101, 4))
_CONE = np.deg2rad(np.arange(-32, 33, 4))
# sharper than 100 deg (acute corners): searched only when nothing is found within +-100 deg
_WIDE = np.deg2rad(np.r_[np.arange(-150, -99, 4), np.arange(102, 151, 4)])
WIDE_TURNS = False                     # set by the node (parameter trace_wide)
ADD_GAP = 0.06               # add-only observations stay this far from known line [m]
_ADD_RADIUS = round(ADD_GAP / RES)
_ADD_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * _ADD_RADIUS + 1,) * 2)


@lru_cache(maxsize=1)
def _bev_conf_tables(x_far, height, width, scale):
    x = x_far - (np.arange(height) + 0.5) * RES
    row = np.clip(1.0 - (x - 0.45) / (1.6 - 0.45) * 0.65, 0.35, 1.0) * 255
    near = np.repeat(row.astype(np.uint8)[:, None], width, axis=1)
    # Scale in float before quantizing, as in the original confidence calculation.
    far = (row * scale).astype(np.uint8)[:, None]
    return near, far


# LF_FAR_CONE="deg,x0" (real field, 2026-12-05): beyond x0 metres ahead only the BEV pixels within
# +-deg of straight ahead update the map (line or empty). V2_01 / ssd_09: the image edge (25-30 deg aside,
# ~1 m ahead) put a line 7-9 cm too near, so the far view of the 1st corner's outgoing line drew a
# diagonal chord at the 2nd corner that planning then followed (inside cut). Unset = off.
# Field copy default ON (V3, 2026-12-05): 22 deg beyond 0.6 m; LF_FAR_CONE=off turns it off.
# P-3 (base_4th 2026-12-06): default OFF again. With the fixed camera pitch (P-1) the 7-9 cm edge error
# was the pitch, and the cone kept empty-cell observations out (V3 wrong cells 0-12 -> 6-23, T3 side
# branch seen +0.70 s later on ssd_02; perception/ANALYSIS.md 3-6). LF_FAR_CONE="22,0.6" turns it on.
try:
    _FAR_CONE = tuple(float(v) for v in os.environ.get('LF_FAR_CONE', 'off').split(','))
except ValueError:
    _FAR_CONE = None


@lru_cache(maxsize=2)
def _far_cone_mask(x_far, y_half, height, width, res, deg, x0):
    x = x_far - (np.arange(height) + 0.5) * res
    y = y_half - (np.arange(width) + 0.5) * res
    keep = (x[:, None] <= x0) | (np.abs(y)[None, :] <= x[:, None] * math.tan(math.radians(deg)))
    return keep.astype(np.uint8) * 255


@lru_cache(maxsize=1)
def _bev_band_table(x_far, height, width, res):
    """Write band of every BEV pixel: 0 near (< 0.6 m), 1 mid (0.6-1.0 m), 2 far (> 1.0 m)."""
    x = x_far - (np.arange(height) + 0.5) * res
    band = np.where(x < p_line_lut.BAND_EDGES[0], p_line_lut.NEAR,
                    np.where(x <= p_line_lut.BAND_EDGES[1], p_line_lut.MID, p_line_lut.FAR)).astype(np.uint8)
    return np.repeat(band[:, None], width, axis=1)


class LineMap:
    logodds = None  # Only logodds maps allocate an evidence layer.
    near = None     # Only near-priority maps allocate the nearest-observation layer.
    near_margin = 20
    near_erase = 0
    far_confirm = 0
    far_conf = 180
    miss_confirm = 0
    miss = None
    edge_guard = 0
    far_miss_keep = 0
    # path layer (map_path_map): class defaults so a map without it has no extra attributes
    path = path_state = _path_in = None
    _pm = None
    _path_dirty = None
    # calibrated per-cell line probability layer (map_p_line): uint8 = probability * 255
    p_line = None
    _p_line_own_hits = False
    # no-line confidence layers (map_noline): raw empty-observation evidence per seen cell.
    # All are None when the option is off, so a map without it allocates nothing extra.
    n_empty = None              # saturating count of empty observations
    nl_band = None              # nearest empty observation: noline_lut.NEAR / MID / FAR / NONE
    nl_hill = None              # 1 = no empty observation on a flat frame yet (hill-only candidate)
    nl_line = None              # 1 = seen as a line at least once (persists across erasure)
    weak_erased = None          # map_noline_weak_keep: 1 = line erased by a weak observation
    # warp each frame only into the patch window its view covers (~3x faster update). The shifted
    # output origin changes OpenCV's fixed-point rounding: a few cells per run differ from the
    # whole-patch warp (test_linemap_equivalence checks the whole-patch path bit for bit)
    fast_warp = True
    _path_calls = 0
    # optional provenance / no-line tags still label a caller-supplied slope; the perception stage
    # always passes 'flat' now that there is no hill handling.
    _OBS_SOURCES = {'flat': 1, 'climb': 2, 'deck': 3, 'descent': 4}
    path_every = 1
    path_tiles = 0
    _plan = None    # the layer hit / snap / trace / confidence read (None = grid)
    src = age = hits = None
    _obs_tick = 0
    _OBS_MAX_AGE = 127
    _OBS_PERIOD = 2 * _OBS_MAX_AGE
    _OBS_UNSET = 254
    _OBS_EXPIRED = 255

    def __init__(self, *, map_mode='legacy', map_l_hit=0.85, map_l_miss=-0.4,
                 map_l_min=-2.0, map_l_max=3.5, map_l_thresh=0.6, map_near_priority=False,
                 map_near_margin=20, map_near_erase=0, map_far_confirm=0, map_far_conf=180,
                 map_miss_confirm=0, map_edge_guard=0, map_far_miss_keep=0,
                 map_path_map=False, map_planning_layer='raw', map_path_every=1,
                 map_path_tiles=0, map_obs_layers=False,
                 map_obs_pending_max_age=0, map_p_line=False,
                 map_noline=False, map_noline_weak_keep=False):
        if map_mode not in ('legacy', 'logodds'):
            raise ValueError(f'Unknown map_mode {map_mode!r}')
        self.grid = np.zeros((SIZE, SIZE), np.uint8)
        self.seen = np.zeros((SIZE, SIZE), np.uint8)     # cells the camera has looked at (restore.py)
        self.frozen = None          # cells the robot has already driven over: never rewritten (freeze())
        self.restored = None        # learned route where the camera has not looked (perception restores)
        # Legacy confidence of every line cell (0-255, see confidence()):
        # near observations high, falling with distance; far-band cells lower; restored cells low
        self.conf = np.zeros((SIZE, SIZE), np.uint8)
        if map_obs_layers:
            max_age = int(map_obs_pending_max_age)
            if not 0 <= max_age <= self._OBS_MAX_AGE:
                raise ValueError('map_obs_pending_max_age must be in 0..127')
            self._obs_pending_max_age = max_age or min(int(map_far_confirm), self._OBS_MAX_AGE)
            self.src = np.zeros_like(self.grid)
            self.age = np.full_like(self.grid, self._OBS_UNSET)
            self.hits = np.zeros_like(self.grid)
        # calibrated line probability (map_p_line). It needs a hit counter and the write band /
        # slope of each accepted positive observation; the band is known from the BEV row, so the
        # only extra state is hits (reused when map_obs_layers already allocates it). The existing
        # grid / seen / conf / obs layers are not altered by this option.
        if map_p_line:
            self.p_line = np.zeros_like(self.grid)
            if self.hits is None:
                self.hits = np.zeros_like(self.grid)
                self._p_line_own_hits = True
        # no-line confidence (map_noline): raw empty observations per seen cell, so the reader can
        # estimate P(truly empty | n_empty, nearest band, hill-only, ever-line, d_line). The layers
        # below are only read by the new accessors; grid / seen / conf / restored / frozen are not
        # changed by this option that is off by default.
        if map_noline_weak_keep and not map_noline:
            raise ValueError('map_noline_weak_keep needs map_noline')
        if map_noline:
            self.n_empty = np.zeros_like(self.grid)
            self.nl_band = np.full_like(self.grid, noline_lut.NONE)
            self.nl_hill = np.ones_like(self.grid)
            self.nl_line = np.zeros_like(self.grid)
            if map_noline_weak_keep:
                self.weak_erased = np.zeros_like(self.grid)
        # near priority: the best (nearest) observation confidence that wrote each cell. A frame
        # may only rewrite a cell it sees from about as near or nearer, so a near view corrects a
        # far one, but a far miss cannot erase a line seen up close (wide view, docs/VERSIONS V7)
        if map_near_priority:
            self.near = np.zeros((SIZE, SIZE), np.uint8)
            self.near_margin = int(map_near_margin)
            self.near_erase = int(map_near_erase)
            self.far_confirm = int(map_far_confirm)
            self.far_conf = int(map_far_conf)
            if self.far_confirm > 1:
                self.pend = np.zeros((SIZE, SIZE), np.uint8)
            # miss confirmation: a line cell is erased only after map_miss_confirm misses in a row
            # (a line seen in 6-12 of 11-17 frames was erased by its last misses at the first corner)
            self.miss_confirm = int(map_miss_confirm)
            # edge guard: a miss within map_edge_guard cells of the view edge never erases a line
            # (a line cut by the edge of the camera's view is detected unreliably; at the first corner
            # the line beyond it was seen only at the far left edge, its last edge misses erased it)
            self.edge_guard = int(map_edge_guard)
            # far miss keep: a miss seen with confidence below this never erases a line. The far
            # quarter of the wide view finds only 31 % of the lines running across it (one pixel row
            # or less; docs/VERSIONS.md "먼 시야 재현율"), so its misses are weak evidence
            self.far_miss_keep = int(map_far_miss_keep)
            if self.miss_confirm > 1:
                self.miss = np.zeros((SIZE, SIZE), np.uint8)
        if map_planning_layer not in ('raw', 'path'):
            raise ValueError(f'Unknown map_planning_layer {map_planning_layer!r}')
        if map_planning_layer == 'path' and not map_path_map:
            raise ValueError("map_planning_layer 'path' needs map_path_map")
        # path layer (path_map.py): the raw grid cleaned and gap-bridged, kept up to date after every
        # update / patch.  path 0/255, path_state 0 unknown / 1 seen empty / 2 line / 3 bridged
        if int(map_path_every) > 1:             # class defaults otherwise (no extra attributes)
            self.path_every = int(map_path_every)
        if int(map_path_tiles) > 0:
            self.path_tiles = int(map_path_tiles)
        if map_path_map:
            from . import path_map          # only when the layer is on
            self._pm = path_map
            self.path = np.zeros((SIZE, SIZE), np.uint8)
            self.path_state = np.zeros((SIZE, SIZE), np.uint8)
            self._path_in = np.zeros((SIZE, SIZE), np.uint8)     # grid as of its last update_path call
            if map_planning_layer == 'path':
                self._plan = self.path
        self.last = None
        if map_mode == 'logodds':
            if not map_l_min <= 0.0 <= map_l_thresh <= map_l_max:
                raise ValueError('Expected map_l_min <= 0 <= map_l_thresh <= map_l_max')
            self.logodds = np.zeros(self.grid.shape, np.float32)
            self._l_min = float(map_l_min)
            self._l_max = float(map_l_max)
            self._l_thresh = float(map_l_thresh)
            weights = np.arange(256, dtype=np.float32) / 255
            self._hit_delta = weights * map_l_hit
            self._miss_delta = weights * map_l_miss

    def freeze(self, x, y, radius):
        """Mark the ground within radius [m] of the robot (odom) as final: later frames skip it."""
        if self.frozen is None:
            self.frozen = np.zeros((SIZE, SIZE), np.uint8)
        cv2.circle(self.frozen, (int(round(x / RES)) + C0, int(round(y / RES)) + C0),
                   int(round(radius / RES)), 255, -1)

    def write_restored(self, restorer, pose, thresh=0.6, length=0.4, radius=1.3, min_x=0.2):
        """Line restoration handed to planning: from every place where the seen line runs into
        never-seen ground ("frontier"), follow the learned route (restore.Restorer) for at most
        `length` m and draw that thin route into self.restored. Refreshed within radius of the
        robot on every call; cells the camera has seen are never restored."""
        from .restore import PRES

        thresh = max(thresh, 0.90)
        length = min(length, 0.12)
        if self.restored is None:
            self.restored = np.zeros((SIZE, SIZE), np.uint8)
        px, py, th = pose
        ci, cj = int(round(py / RES)) + C0, int(round(px / RES)) + C0
        r = int(radius / RES)
        self.restored[:] = 0          # only the current guess: old guesses would come back as ghost lines on revisits
        line, seen = restorer.patch(self, pose)
        unseen_near = cv2.dilate((seen == 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        front = (line > 0) & unseen_near
        if not front.any():
            return
        prob = restorer.route(self, pose)
        n, lab = cv2.connectedComponents(front.astype(np.uint8), connectivity=8)
        ly, lx = np.nonzero(line > 0)
        lxr, lyr = restorer.to_robot(lx, ly)
        interior = (line > 0) & (seen > 0) & ~unseen_near
        interior_rc = np.column_stack(np.nonzero(interior))
        c, s = math.cos(th), math.sin(th)
        for k in range(1, n):
            rows, cols = np.nonzero(lab == k)
            xs, ys = restorer.to_robot(cols, rows)
            eligible = xs > min_x          # min_x near the far edge: only restore past the view's end, not where a curve leaves it sideways
            if not eligible.any():
                continue
            xs, ys = xs[eligible], ys[eligible]
            pixels = np.column_stack((rows[eligible], cols[eligible]))
            center = pixels.mean(axis=0)
            offsets = center - interior_rc
            local = offsets[np.sum(offsets ** 2, axis=1) < (0.12 / PRES) ** 2]
            pick = int(np.argmax(xs))
            if len(local):
                outward = local.mean(axis=0)
                if np.linalg.norm(outward) > 0:
                    pick = int(np.argmax((pixels - center) @ outward))
            start = (float(xs[pick]), float(ys[pick]))
            near = np.hypot(lxr - start[0], lyr - start[1]) < 0.12
            order = np.argsort(-np.hypot(lxr[near] - start[0], lyr[near] - start[1]))
            known = list(zip(lxr[near][order], lyr[near][order]))       # farthest first, start last
            chain = restorer.extend_ridge(prob, start, known, length, thresh, min_mean=0.98)
            for x, y in chain:
                X = px + x * c - y * s
                Y = py + x * s + y * c
                i, j = int(round(Y / RES)) + C0, int(round(X / RES)) + C0
                if not (1 <= i < SIZE - 1 and 1 <= j < SIZE - 1):
                    continue
                stamp = self.seen[i - 1:i + 2, j - 1:j + 2] == 0          # never over seen ground
                self.restored[i - 1:i + 2, j - 1:j + 2][stamp] = 255

    RESTORED_CONF = 80          # confidence reported for a restored (never seen) cell
    FAR_BAND_SCALE = 0.6        # far band (full-res strip near the horizon) vs near range

    def confidence(self, X, Y):
        """Line confidence in 0..1, with a sigmoid posterior on seen cells in logodds mode."""
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        if not (0 <= i < SIZE and 0 <= j < SIZE):
            return 0.0
        if self._plan is not None:
            return self.path_confidence(X, Y)
        if self.logodds is not None and self.seen[i, j]:
            evidence = float(self.logodds[i, j])
            tail = math.exp(-abs(evidence))
            return (1.0 if evidence >= 0.0 else tail) / (1.0 + tail)
        if self.grid[i, j] > 0:
            return self.conf[i, j] / 255.0
        if self.restored is not None and self.restored[i, j] > 0:
            return self.RESTORED_CONF / 255.0
        return 0.0

    def line_probability(self, X, Y):
        """Calibrated probability in [0, 1] of a line cell, or NaN when the layer is absent.

        ``nan`` means "no calibrated layer here": ``map_p_line`` is off, or this is the split
        mirror whose patch does not carry p_line. When the layer is present, the return value is
        0.0 for a cell that is not a line / has not been seen / is outside the map, and the stored
        write probability for a line cell. Add-only line cells carry their write probability too.
        """
        if self.p_line is None:
            return float('nan')
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        if not (0 <= i < SIZE and 0 <= j < SIZE) or self.grid[i, j] == 0:
            return 0.0
        return float(self.p_line[i, j]) / 255.0

    def _noline_line_distance(self, X, Y, cap=0.105):
        """Distance [m] from the cell centre to the nearest grid line, capped at ``cap``.

        The LUT's last d_line bin is everything above 10 cm, so a 10.5 cm window gives the same bin as
        the offline 0.30 m cap at about a quarter of the cost (the judge may read hundreds of cells).

        Computed from ``grid`` when read (the distance is not stored). A 0.30 m window is all the
        LUT's last bin needs; a cell with no line inside it returns the cap.
        """
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        r = int(math.ceil(cap / RES))
        i0, i1 = max(0, i - r), min(SIZE, i + r + 1)
        j0, j1 = max(0, j - r), min(SIZE, j + r + 1)
        rows, cols = np.nonzero(self.grid[i0:i1, j0:j1])
        if rows.size == 0:
            return float(cap)
        d = np.hypot(rows + i0 - i, cols + j0 - j) * RES
        return float(min(float(d.min()), cap))

    def empty_probability(self, X, Y):
        """Calibrated P(truly empty: GT ink > 3 cm) for a seen non-line cell.

        NaN when ``map_noline`` is off (the split mirror has no such layers either) or the cell is
        unseen. 0.0 on a line cell. ``map_noline_weak_keep`` cells still get their LUT value here;
        only ``line_state`` makes them uncertain.
        """
        if self.n_empty is None:
            return float('nan')
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        if not (0 <= i < SIZE and 0 <= j < SIZE) or self.seen[i, j] == 0:
            return float('nan')
        if self.grid[i, j] > 0:
            return 0.0
        ne = int(self.n_empty[i, j])
        band = int(self.nl_band[i, j]) if ne > 0 else noline_lut.NONE
        # LUT hill axis: 0 = hill-only (no flat empty observation), 1 = flat / n_empty == 0.
        hill = 0 if (ne > 0 and self.nl_hill[i, j] > 0) else 1
        nlb = int(self.nl_line[i, j] > 0 or (self.hits is not None and self.hits[i, j] > 0))
        d = self._noline_line_distance(X, Y)
        return noline_lut.empty_probability(noline_lut.d_line_bin(d), noline_lut.ne_bin(ne),
                                            band, hill, nlb)

    def line_state(self, X, Y):
        """Three-state map read: 1 sure line, -1 sure empty, 0 uncertain, NaN unseen / no layers.

        A sure line needs ``grid > 0`` and the calibrated ``p_line`` layer >= 0.95. With
        ``map_p_line`` off there is no calibrated line probability, so this never returns 1: a
        line cell is 0 (uncertain). A sure empty cell is seen, not a line, and
        ``empty_probability >= 0.998``. A cell erased by a weak observation
        (``map_noline_weak_keep``) stays 0 until a near (< 0.6 m) empty observation clears it.
        Without ``map_noline`` every cell is NaN.
        """
        if self.n_empty is None:
            return float('nan')
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        if not (0 <= i < SIZE and 0 <= j < SIZE) or self.seen[i, j] == 0:
            return float('nan')
        if self.grid[i, j] > 0:
            if self.p_line is None:
                return 0
            return 1 if float(self.p_line[i, j]) / 255.0 >= noline_lut.SURE_LINE else 0
        if self.weak_erased is not None and self.weak_erased[i, j] > 0:
            return 0
        return -1 if self.empty_probability(X, Y) >= noline_lut.SURE_EMPTY else 0

    def _update_noline(self, world, foot, raw_obs, band, sl_name):
        """Accumulate the raw empty-observation features and the ever-line flag.

        ``foot`` is the raw warped valid footprint (before near-priority / frozen narrowing) and
        ``raw_obs`` the raw warped line mask > 100, matching the definition used to fit the LUT.
        """
        empty = foot & ~raw_obs
        if empty.any():
            ne = self.n_empty[world]
            np.add(ne, 1, out=ne, where=empty & (ne < 255))
            if band is not None:
                b = self.nl_band[world]
                np.minimum(b, band, out=b, where=empty)
                if self.weak_erased is not None:
                    near_empty = empty & (band == noline_lut.NEAR)
                    if near_empty.any():
                        self.weak_erased[world][near_empty] = 0
            if sl_name == 'flat':
                self.nl_hill[world][empty] = 0
        line_obs = foot & raw_obs
        if line_obs.any():
            self.nl_line[world][line_obs] = 1

    def _update_p_line(self, world, positive, band, hill):
        """Write p_line for accepted positive observations (and bump the hit counter when this map
        owns it); call after any _record_obs so the LUT sees the new hit count."""
        if self.p_line is None or not positive.any():
            return None
        hits = self.hits[world]
        if self._p_line_own_hits:
            np.add(hits, 1, out=hits, where=positive & (hits < 255))
        self.p_line[world][positive] = p_line_lut.probabilities_u8(
            hits[positive], band[positive], hill)
        return None

    def _obs_index(self, x, y):
        if self.src is not None:
            i = int(round(y / RES)) + C0
            j = int(round(x / RES)) + C0
            if 0 <= i < SIZE and 0 <= j < SIZE:
                return i, j
        return None

    def source(self, x, y):
        """Slope code of the latest accepted positive raw-map observation, or 0."""
        idx = self._obs_index(x, y)
        return 0 if idx is None else int(self.src[idx])

    def _elapsed_observations(self, idx):
        stamp = int(self.age[idx])
        if stamp == self._OBS_EXPIRED:
            return self._OBS_MAX_AGE
        return min(self._OBS_MAX_AGE, (self._obs_tick - stamp) % self._OBS_PERIOD)

    def observation_age(self, x, y):
        """Map updates since the latest confirmation, capped at 127, or None."""
        idx = self._obs_index(x, y)
        if idx is None or self.hits[idx] == 0:
            return None
        return self._elapsed_observations(idx)

    def observation_hits(self, x, y):
        """Accepted positive observations since the last raw-line erasure, capped at 255."""
        idx = self._obs_index(x, y)
        return 0 if idx is None else int(self.hits[idx])

    def certainty(self, x, y):
        """Raw observation confidence weighted by repeated hits and recency."""
        idx = self._obs_index(x, y)
        if idx is None or self.hits[idx] == 0 or self.grid[idx] == 0:
            return 0.0
        if self.logodds is None:
            base = self.conf[idx] / 255.0
        else:
            ev = float(self.logodds[idx])
            base = 1.0 / (1.0 + math.exp(-ev)) if ev >= 0 else math.exp(ev) / (1.0 + math.exp(ev))
        repeated = 0.5 + 0.5 * min(int(self.hits[idx]), 4) / 4
        recent = 1.0 - 0.5 * self._elapsed_observations(idx) / self._OBS_MAX_AGE
        return float(base * repeated * recent)

    def pending(self, x, y):
        """Current consecutive far sightings while the far-confirm gate is holding a cell."""
        idx = self._obs_index(x, y)
        if self._pending_age_at(idx) is None:
            return 0
        return int(self.pend[idx])

    def pending_age(self, x, y):
        """Updates since the latest still-pending observation, or None."""
        return self._pending_age_at(self._obs_index(x, y))

    def _pending_age_at(self, idx):
        if idx is None or self.grid[idx] != 0 or self.age[idx] >= self._OBS_UNSET:
            return None
        elapsed = (self._obs_tick - int(self.age[idx])) % self._OBS_PERIOD
        return elapsed if elapsed <= self._obs_pending_max_age else None

    def _advance_obs_clock(self):
        self._obs_tick = (self._obs_tick + 1) % self._OBS_PERIOD
        # Expire the half-ring about to be reused. Its old stamps are already
        # at least 127 updates old, so they cannot alias a fresh confirmation.
        if self._obs_tick == 0:
            self.age[self.age < self._OBS_MAX_AGE] = self._OBS_EXPIRED
        elif self._obs_tick == self._OBS_MAX_AGE:
            old = (self.age >= self._OBS_MAX_AGE) & (self.age < self._OBS_PERIOD)
            self.age[old] = self._OBS_EXPIRED

    def _record_obs(self, window, positive, source):
        self.src[window][positive] = source
        self.age[window][positive] = self._obs_tick
        hits = self.hits[window]
        np.add(hits, 1, out=hits, where=positive & (hits < 255))

    @staticmethod
    def _bev_conf(far_mask=None):
        """Per-BEV-pixel confidence: 1.0 up to 0.45 m ahead, falling linearly to 0.35 at 1.6 m;
        far-band pixels scaled by FAR_BAND_SCALE."""
        near, far = _bev_conf_tables(vision.X_FAR, vision.BH, vision.BW, LineMap.FAR_BAND_SCALE)
        if far_mask is None:
            return near.copy()
        return np.where(far_mask > 0, far, near)

    def update(self, bev_mask, bev_valid, pose, add_only=None, far_mask=None, slope='flat', elev=0.0):
        """Update the part of the map currently seen by the camera.

        add_only (BEV mask, optional): there the observation is less trusted. It never
        erases, and adds line only where the map has no line within ADD_GAP (fills what
        was never seen, e.g. a corner arc, without drawing a second, shifted copy of a
        known line).
        Returns the map window written, (i0, j0, rows, cols), or None when off the map.
        """
        if _FAR_CONE is not None and bev_valid is not None and bev_valid.shape == (vision.BH, vision.BW):
            bev_valid = cv2.bitwise_and(bev_valid, _far_cone_mask(vision.X_FAR, vision.Y_HALF, vision.BH, vision.BW,
                                                                  RES, _FAR_CONE[0], _FAR_CONE[1]))
        px, py, th = pose
        ox = int(round(px / RES)) + C0 - PATCH // 2
        oy = int(round(py / RES)) + C0 - PATCH // 2
        if ox < 0 or oy < 0 or ox + PATCH > SIZE or oy + PATCH > SIZE:
            return
        obs_layers = self.src is not None
        if obs_layers:
            self._advance_obs_clock()
        c, s = math.cos(th), math.sin(th)
        # BEV pixel (col,row) -> robot (x,y) -> odom -> patch pixel
        ax, ay = vision.X_FAR, vision.Y_HALF
        tx = px / RES + C0 - ox
        ty = py / RES + C0 - oy
        m = np.float32([
            [s, -c, (c * ax - s * ay) / RES + tx],
            [-c, -s, (s * ax + c * ay) / RES + ty],
        ])
        # warp only into the patch window the seen BEV area covers (an integer shift of the output
        # origin keeps OpenCV's sampling identical); ~5x fewer pixels than the whole patch
        bx, by, bw_, bh_ = cv2.boundingRect(bev_valid)
        if not self.fast_warp or bw_ == 0:
            bx, by, bw_, bh_ = -10 ** 6, -10 ** 6, 3 * 10 ** 6, 3 * 10 ** 6     # whole patch
        cx = np.float32([bx - 1, bx + bw_ + 1, bx - 1, bx + bw_ + 1])
        cy = np.float32([by - 1, by - 1, by + bh_ + 1, by + bh_ + 1])
        px_ = m[0, 0] * cx + m[0, 1] * cy + m[0, 2]
        py_ = m[1, 0] * cx + m[1, 1] * cy + m[1, 2]
        x0 = max(0, int(math.floor(px_.min())) - 2)
        y0 = max(0, int(math.floor(py_.min())) - 2)
        x1 = min(PATCH, int(math.ceil(px_.max())) + 3)
        y1 = min(PATCH, int(math.ceil(py_.max())) + 3)
        if x1 <= x0 or y1 <= y0:
            x0, y0, x1, y1 = 0, 0, PATCH, PATCH
        m[0, 2] -= x0
        m[1, 2] -= y0
        warp_size = (x1 - x0, y1 - y0)
        obs_w = cv2.warpAffine(bev_mask, m, warp_size, flags=cv2.INTER_LINEAR) > 100
        val = cv2.warpAffine(bev_valid, m, warp_size, flags=cv2.INTER_NEAREST)
        # the debug image keeps the full patch: the window arrays below are views into it, so the
        # in-place narrowing of seen further down shows there as before
        obs_full = np.zeros((PATCH, PATCH), bool)
        seen_full = np.zeros((PATCH, PATCH), bool)
        obs_full[y0:y1, x0:x1] = obs_w
        seen_full[y0:y1, x0:x1] = val > 0
        debug = (ox, oy, obs_full, seen_full)
        obs, seen = obs_full[y0:y1, x0:x1], seen_full[y0:y1, x0:x1]
        ox += x0
        oy += y0

        # Crop after warping to preserve OpenCV's sampling at the original patch origin.
        cobs = cv2.warpAffine(self._bev_conf(far_mask), m, warp_size, flags=cv2.INTER_NEAREST)
        band_w = None
        if self.p_line is not None or self.n_empty is not None:
            band_w = cv2.warpAffine(_bev_band_table(vision.X_FAR, vision.BH, vision.BW, RES),
                                    m, warp_size, flags=cv2.INTER_NEAREST)
        x, y, width, height = cv2.boundingRect(seen.view(np.uint8))
        region = np.s_[y:y + height, x:x + width]
        world = np.s_[oy + y:oy + y + height, ox + x:ox + x + width]
        obs = obs[region]
        seen = seen[region]
        self.seen[world][seen] = 255
        # map_noline: the raw valid footprint and raw line mask of this used frame, before frozen /
        # near-priority / add-only / far-confirm narrowing (the definition used to fit the LUT).
        noline_foot = seen.copy() if self.n_empty is not None else None
        noline_line = obs.copy() if self.n_empty is not None else None
        if self.restored is not None:
            self.restored[world][seen] = 0
        if self.frozen is not None:
            seen &= self.frozen[world] == 0
        sl_name = slope if isinstance(slope, str) else {0: 'flat', 1: 'climb', 2: 'deck', 3: 'descent'}.get(int(slope), 'flat')
        if obs_layers:
            source = self._OBS_SOURCES.get(sl_name, 0)
            age_win = self.age[world]

        win = self.grid[world]
        cwin = self.conf[world]
        cobs = cobs[region]
        if band_w is not None:
            band_w = band_w[region]
        band_nl = None
        if self.n_empty is not None:
            # Band of each destination cell from its exact robot-frame x, matching the offline
            # extraction (noline_extract.py). The warped BEV band table can flip cells within half a
            # BEV pixel (2.5 mm) of the 0.6 / 1.0 m boundaries; the LUT was fitted on this exact x.
            rr = (np.arange(world[0].start, world[0].stop) - C0) * RES - py
            cc = (np.arange(world[1].start, world[1].stop) - C0) * RES - px
            xr_nl = s * rr[:, None] + c * cc[None, :]
            band_nl = np.where(xr_nl < 0.6, noline_lut.NEAR,
                               np.where(xr_nl <= 1.0, noline_lut.MID, noline_lut.FAR)).astype(np.uint8)
            self._update_noline(world, noline_foot, noline_line, band_nl, sl_name)
        p_line_hill = sl_name != 'flat'
        if self.near is not None:
            nwin = self.near[world]
            if self.near_margin == 0:
                seen &= cobs >= nwin
            else:
                seen &= cobs.astype(np.int16) + self.near_margin >= nwin
        if add_only is not None:
            add = val if add_only is bev_valid else cv2.warpAffine(
                add_only, m, warp_size, flags=cv2.INTER_NEAREST)
            add = add[region] > 0
            candidates = add & seen & obs
            seen &= ~add

            bx, by, bw, bh = cv2.boundingRect(candidates.view(np.uint8))
            if bw:
                # Read the original grid, including neighbors outside the valid footprint.
                # Clip the halo to the old patch to retain its dilation border behavior.
                left = max(0, x + bx - _ADD_RADIUS)
                top = max(0, y + by - _ADD_RADIUS)
                right = min(PATCH, x + bx + bw + _ADD_RADIUS)
                bottom = min(PATCH, y + by + bh + _ADD_RADIUS)
                known = cv2.dilate(self.grid[oy + top:oy + bottom, ox + left:ox + right],
                                   _ADD_KERNEL)
                kx, ky = x + bx - left, y + by - top
                box = np.s_[by:by + bh, bx:bx + bw]
                new = candidates[box] & (known[ky:ky + bh, kx:kx + bw] == 0)
                if self.logodds is None:
                    win[box][new] = 255
                    cwin[box][new] = cobs[box][new]
                    add_world = np.s_[oy + y + by:oy + y + by + bh,
                                      ox + x + bx:ox + x + bx + bw]
                    if obs_layers:
                        self._record_obs(add_world, new, source)
                    if self.p_line is not None:
                        self._update_p_line(add_world, new, band_w[box], p_line_hill)
                else:
                    # Eligible add-only hits accumulate until they cross the line threshold.
                    seen[box] |= new

        if width and self.near is not None and self.far_confirm > 1:
            # a line seen only from far away enters the map after far_confirm consecutive sightings
            # (shadows / glints flicker from frame to frame, a painted line does not)
            req = self.far_confirm
            pwin = self.pend[world]
            far_new = obs & seen & (win == 0) & (cobs < self.far_conf)
            np.add(pwin, far_new.astype(np.uint8), out=pwin, where=far_new)
            pwin[seen & ~obs] = 0
            held = far_new & (pwin < req)
            if obs_layers:
                age_win[seen & (win == 0) & (age_win != self._OBS_UNSET)] = self._OBS_UNSET
                age_win[held] = self._obs_tick
            obs = obs & ~held
        if width and self.near is not None and self.edge_guard > 0:
            k = 2 * self.edge_guard + 1
            inner = cv2.erode((bev_valid > 0).astype(np.uint8), np.ones((k, k), np.uint8), borderValue=0)
            inner = cv2.warpAffine(inner, m, warp_size, flags=cv2.INTER_NEAREST)[region] > 0
            seen &= ~(~obs & (win > 0) & ~inner)                 # edge misses keep the line
        if width and self.near is not None and self.far_miss_keep > 0:
            seen &= ~(~obs & (win > 0) & (cobs < self.far_miss_keep))   # far misses keep the line
        miss_req = self.miss_confirm
        if width and self.near is not None and miss_req > 1:
            mwin = self.miss[world]
            missed = seen & ~obs & (win > 0)
            np.add(mwin, missed.astype(np.uint8), out=mwin, where=missed)
            mwin[seen & obs] = 0
            seen &= ~(missed & (mwin < miss_req))      # keep the line until enough misses
        elif width and self.miss is not None:
            self.miss[world][seen] = 0
        if width and self.near is not None and self.near_erase:
            # a miss erases a line only when seen clearly nearer than whatever drew it: at the same
            # distance 'line' wins (a far line seen in 13 of 15 frames was erased by the last miss)
            seen &= ~((~obs) & (win > 0) & (cobs.astype(np.int16) < nwin.astype(np.int16) + self.near_erase))
        if width:
            was_line = (win > 0).copy() if self.weak_erased is not None else None
            seen_u8 = seen.view(np.uint8)
            if self.logodds is None:
                line = cv2.compare(obs.view(np.uint8), 0, cv2.CMP_GT)
                cv2.copyTo(line, seen_u8, win)
                cv2.copyTo(cv2.bitwise_and(cobs, line), seen_u8, cwin)
            else:
                evidence = self.logodds[world]
                delta = cv2.LUT(cobs, self._miss_delta)
                cv2.copyTo(cv2.LUT(cobs, self._hit_delta), obs.view(np.uint8), delta)
                delta += evidence
                np.clip(delta, self._l_min, self._l_max, out=delta)
                cv2.copyTo(delta, seen_u8, evidence)
                active = (delta > self._l_thresh).astype(np.uint8) * 255
                cv2.copyTo(active, seen_u8, win)
            if self.weak_erased is not None:
                # A line erased by a weak observation stays erased in the grid (bit-identical), but
                # is flagged uncertain. Weak = this frame's empty observation came from the far band
                # (> 1.0 m) or from a non-flat (deck / hill) frame. A near empty observation clears it
                # in _update_noline above.
                erased = was_line & (win == 0) & ~obs
                if erased.any():
                    weak = (band_nl == noline_lut.FAR) | (sl_name != 'flat')
                    flag = erased & weak
                    if flag.any():
                        self.weak_erased[world][flag] = 1
            written = seen & obs & (win > 0)
            if obs_layers:
                self._record_obs(world, written, source)
                erased = seen & (win == 0) & (self.hits[world] > 0)
                self.src[world][erased] = 0
                age_win[erased] = self._OBS_UNSET
                self.hits[world][erased] = 0
            if self.p_line is not None:
                self._update_p_line(world, written, band_w, p_line_hill)
                self.p_line[world][win == 0] = 0          # erased / never a line
                if self._p_line_own_hits:
                    self.hits[world][win == 0] = 0
        if self.near is not None and width:
            observed = cv2.bitwise_and(cobs, cobs, mask=seen.view(np.uint8))
            cv2.max(nwin, observed, dst=nwin)
        self.last = debug
        # every layer this call wrote lies in this window (map rows / cols): the split map node
        # sends it to planning (map.last's seen is narrowed in place above, so it can be smaller)
        rect = (oy + y, ox + x, height, width)
        if self.path is not None:
            self.update_path(rect)
        return rect

    # ---- path layer -------------------------------------------------------------------
    PATH_TILE = 128             # cells: rebuild unit (0.64 m)
    PATH_HALO = 40              # cells: context around a tile, >= bridge reach (0.12 m = 24 cells + 5) + end direction
    BRIDGE_CONF = 100           # confidence reported for a bridged (never observed) cell

    def update_path(self, rect):
        """Refresh path / path_state after the map window rect = (i0, j0, rows, cols) changed (grid /
        seen). A grid change marks each tile whose halo includes that cell for rebuilding.
        Rebuilt tiles use the current grid and near-floor observations in their halo.
        path_state is refreshed over rect and the rebuilt tiles.
        Returns the bounding box of rect and the rebuilt tiles."""
        if self.path is None or rect is None or rect[2] <= 0 or rect[3] <= 0:
            return rect
        i0, j0, rows, cols = rect
        win = np.s_[i0:i0 + rows, j0:j0 + cols]
        old = self._path_in[win]
        grid = self.grid[win]
        changed = cv2.compare(grid, old, cv2.CMP_NE)
        regions = [rect]
        total = rect
        t, h = self.PATH_TILE, self.PATH_HALO
        n = -(-SIZE // t)
        if self._path_dirty is None:
            self._path_dirty = np.zeros((n, n), bool)
        flag = self._path_dirty
        self._path_calls += 1
        points = cv2.findNonZero(changed)
        if points is not None:
            old[...] = grid
            xs, ys = points[:, 0, :].T
            # a tile is affected by a changed cell within h of it (h < t: at most two tiles per axis)
            ylo, yhi = np.maximum(ys + i0 - h, 0) // t, np.minimum(ys + i0 + h, SIZE - 1) // t
            xlo, xhi = np.maximum(xs + j0 - h, 0) // t, np.minimum(xs + j0 + h, SIZE - 1) // t
            for yy in (ylo, yhi):
                for xx in (xlo, xhi):
                    flag[yy, xx] = True
        # map_path_every N: rebuild the tiles that changed since the last rebuild every N-th update
        # (the layer lags the grid by < N frames; at 30 Hz and N = 5 that is 0.17 s, 4 cm at 0.25 m/s)
        if flag.any() and self._path_calls % self.path_every == 0:
            todo = np.argwhere(flag)
            if self.path_tiles > 0 and len(todo) > self.path_tiles:
                # a fixed budget per update keeps the worst frame short: nearest the view first
                cy, cx = (i0 + rows / 2) / t, (j0 + cols / 2) / t
                todo = todo[np.argsort((todo[:, 0] + 0.5 - cy) ** 2 + (todo[:, 1] + 0.5 - cx) ** 2)]
                todo = todo[:self.path_tiles]
            for ty, tx in todo:
                a0, b0 = ty * t, tx * t
                a1, b1 = min(SIZE, a0 + t), min(SIZE, b0 + t)
                tr = self._build_tile(a0, b0, a1, b1, h)
                regions.append(tr)
                ti0, tj0, trw, trc = total
                ui0, uj0 = min(ti0, tr[0]), min(tj0, tr[1])
                ui1 = max(ti0 + trw, tr[0] + tr[2])
                uj1 = max(tj0 + trc, tr[1] + tr[3])
                total = (ui0, uj0, ui1 - ui0, uj1 - uj0)
                flag[ty, tx] = False
        for r in regions:
            self._refresh_state(r)
        return total

    def _build_tile(self, a0, b0, a1, b1, h):
        c0, d0, c1, d1 = max(0, a0 - h), max(0, b0 - h), min(SIZE, a1 + h), min(SIZE, b1 + h)
        raw = self.grid[c0:c1, d0:d1] > 0
        inner = np.s_[a0 - c0:a1 - c0, b0 - d0:b1 - d0]
        out = self.path[a0:a1, b0:b1]
        sta = self.path_state[a0:a1, b0:b1]
        use_floor = self.near is not None and self.conf[c0:c1, d0:d1].any()
        clean, bridges = self._pm.build_tile(
            raw, self.seen[c0:c1, d0:d1], self.near[c0:c1, d0:d1] if use_floor else None, inner)
        if bridges is None:
            out[...] = clean[inner].astype(np.uint8) * 255
            sta[...] = 0
        else:
            out[...] = (clean[inner] | bridges[inner]).astype(np.uint8) * 255
            sta[...] = bridges[inner].astype(np.uint8) * 3
        return (a0, b0, a1 - a0, b1 - b0)

    def _refresh_state(self, rect):
        i0, j0, rows, cols = rect
        win = np.s_[i0:i0 + rows, j0:j0 + cols]
        grid = self.grid[win]
        if not grid.size:
            return
        st = self.path_state[win]
        bridge = st == 3
        observed = cv2.threshold(self.seen[win], 0, 1, cv2.THRESH_BINARY)[1]
        line = cv2.threshold(grid, 0, 2, cv2.THRESH_BINARY)[1]
        np.maximum(observed, line, out=st)
        if bridge.any():
            bridge &= (self.path[win] > 0) & (grid == 0)
            np.copyto(st, 3, where=bridge)

    def _layer(self):
        return self._plan if self._plan is not None else self.grid

    # read functions on the path layer (fall back to the raw grid when the layer is off)
    def path_hit(self, X, Y):
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        if 0 <= i < SIZE and 0 <= j < SIZE:
            return (self.path if self.path is not None else self.grid)[i, j] > 0
        return False

    def path_state_at(self, X, Y):
        """0 unknown, 1 seen empty, 2 line, 3 bridged (always 0 / 1 / 2 without the path layer)."""
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        if not (0 <= i < SIZE and 0 <= j < SIZE):
            return 0
        if self.path_state is not None:
            return int(self.path_state[i, j])
        return 2 if self.grid[i, j] > 0 else (1 if self.seen[i, j] else 0)

    def path_confidence(self, X, Y):
        """Confidence 0..1 of a path line cell: the observation confidence of the cell that wrote it,
        BRIDGE_CONF for a bridged cell, 0 off the line."""
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        if not (0 <= i < SIZE and 0 <= j < SIZE):
            return 0.0
        if self.path is None:
            return self.conf[i, j] / 255.0 if self.grid[i, j] > 0 else 0.0
        if self.grid[i, j] > 0:
            return self.conf[i, j] / 255.0
        return self.BRIDGE_CONF / 255.0 if self.path[i, j] > 0 else 0.0

    def path_snap(self, X, Y, radius=0.06):
        return self.snap(X, Y, radius, layer=self.path if self.path is not None else self.grid)

    def path_trace(self, X, Y, h, length=0.8, step=0.02):
        saved = self._plan
        self._plan = self.path if self.path is not None else self.grid
        try:
            return self.trace(X, Y, h, length, step)
        finally:
            self._plan = saved

    # obstacle layer (obstacle_detect): 255 where a box footprint was last seen, cleared where the
    # camera later saw open ground. Allocated on first use.
    obstacle = None

    def update_obstacles(self, obst, valid, pose):
        """Write this frame's BEV obstacle footprint (obst) and clear the open ground it saw."""
        if self.obstacle is None:
            self.obstacle = np.zeros((SIZE, SIZE), np.uint8)
        px, py, th = pose
        c, s = math.cos(th), math.sin(th)
        bh, bw = valid.shape
        if not hasattr(self, '_obs_xy') or self._obs_xy[0].shape != (bh, bw):
            rows, cols = np.mgrid[0:bh, 0:bw]
            self._obs_xy = vision.bev_to_robot(cols + 0.5, rows + 0.5)
        xr, yr = self._obs_xy
        free = valid > 0
        box = obst > 0 if obst is not None else np.zeros_like(free)
        free &= ~box
        for sel, val in ((free, 0), (box, 255)):
            x, y = xr[sel], yr[sel]
            i = np.rint((py + s * x + c * y) / RES).astype(np.int64) + C0
            j = np.rint((px + c * x - s * y) / RES).astype(np.int64) + C0
            ok = (i >= 0) & (i < SIZE) & (j >= 0) & (j < SIZE)
            self.obstacle[i[ok], j[ok]] = val

    def obstacle_at(self, X, Y, radius=0.0):
        """True if the obstacle layer has a box within radius [m] of (X, Y)."""
        if self.obstacle is None:
            return False
        i, j = int(round(Y / RES)) + C0, int(round(X / RES)) + C0
        r = int(math.ceil(radius / RES))
        i0, i1, j0, j1 = max(0, i - r), min(SIZE, i + r + 1), max(0, j - r), min(SIZE, j + r + 1)
        return bool(i0 < i1 and j0 < j1 and self.obstacle[i0:i1, j0:j1].any())

    def hit(self, X, Y):
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        if 0 <= i < SIZE and 0 <= j < SIZE:
            return self._layer()[i, j] > 0 or (self.restored is not None and self.restored[i, j] > 0)
        return False

    def snap(self, X, Y, radius=0.06, layer=None):
        """Centre of the line nearest to (X, Y), or None."""
        r = int(radius / RES)
        i0 = int(round(Y / RES)) + C0
        j0 = int(round(X / RES)) + C0
        if i0 - r < 0 or j0 - r < 0 or i0 + r >= SIZE or j0 + r >= SIZE:
            return None
        win = (self._layer() if layer is None else layer)[i0 - r:i0 + r + 1, j0 - r:j0 + r + 1]
        if self.restored is not None:
            win = np.maximum(win, self.restored[i0 - r:i0 + r + 1, j0 - r:j0 + r + 1])
        ii, jj = np.nonzero(win)
        if ii.size == 0:
            return None
        d2 = (ii - r) ** 2 + (jj - r) ** 2
        k = int(np.argmin(d2))
        if d2[k] > r * r:
            return None
        near = (np.abs(ii - ii[k]) <= 3) & (np.abs(jj - jj[k]) <= 3)
        return ((j0 - r + jj[near].mean() - C0) * RES, (i0 - r + ii[near].mean() - C0) * RES)

    def _clusters(self, X, Y, h, radius, span=_ANGLES):
        """Directions (relative to h) in which the line continues at `radius`."""
        flags = self._ring(X, Y, h, radius, span)
        out, s = [], None
        for i, f in enumerate(flags):
            if f and s is None:
                s = i
            if not f and s is not None:
                out.append(0.5 * (span[s] + span[i - 1]))
                s = None
        if s is not None:
            out.append(0.5 * (span[s] + span[-1]))
        return out

    def _ring(self, X, Y, h, radius, span):
        """hit() at every angle of `span` in one vectorised lookup (same cells as hit())."""
        ang = h + np.asarray(span)
        i = np.rint((Y + radius * np.sin(ang)) / RES).astype(np.int64) + C0
        j = np.rint((X + radius * np.cos(ang)) / RES).astype(np.int64) + C0
        ok = (i >= 0) & (i < SIZE) & (j >= 0) & (j < SIZE)
        flags = np.zeros(len(ang), bool)
        ii, jj = i[ok], j[ok]
        hit = self._layer()[ii, jj] > 0
        if self.restored is not None:
            hit |= self.restored[ii, jj] > 0
        flags[ok] = hit
        return flags.tolist()

    def _branch_runs(self, X, Y, h, a, radii=(0.08, 0.14, 0.20), tol=math.radians(30)):
        """The line seen at angle a (relative to h) at the 3 cm ring goes on at every radius in
        `radii` within `tol` of a: a branch at least ~20 cm long (finish-bar arms are 10 cm, a
        corner drawn twice leaves 13 cm stubs).

        J-2 (2026-12-06, base_4th): each ring angle counts as line when the ring point OR one of its
        4 neighbours one cell away (+-RES in x or y) is line, i.e. the ring is dilated by one cell.
        A thin or slightly broken branch line (ssd_02 / V3 north 3-way: the 4 deg samples fell
        between line cells) was missed and the junction went unresolved. Same as the planning
        part's replay variant 'b2' (planning/tools/p2_variants.py)."""
        return all(any(abs(c - a) <= tol for c in self._clusters_dilated(X, Y, h, rad)) for rad in radii)

    def _clusters_dilated(self, X, Y, h, radius, span=_ANGLES):
        """_clusters() on a ring dilated by one cell (J-2): an angle is set when hit() is true at
        the ring point or at one of its 4 neighbours (+-RES in x or y)."""
        flags = np.zeros(len(span), bool)
        for dx, dy in ((0.0, 0.0), (RES, 0.0), (-RES, 0.0), (0.0, RES), (0.0, -RES)):
            flags |= np.asarray(self._ring(X + dx, Y + dy, h, radius, span), bool)
        out, s = [], None
        for i, f in enumerate(flags):
            if f and s is None:
                s = i
            if not f and s is not None:
                out.append(0.5 * (span[s] + span[i - 1]))
                s = None
        if s is not None:
            out.append(0.5 * (span[s] + span[-1]))
        return out

    def _cell_conf(self, X, Y):
        """conf (0-255) of the line cell at / next to (X, Y), -1 if no line there."""
        i, j = int(round(Y / RES)) + C0, int(round(X / RES)) + C0
        if not (1 <= i < SIZE - 1 and 1 <= j < SIZE - 1):
            return -1
        g = self._layer()[i - 1:i + 2, j - 1:j + 2] > 0
        if not g.any():
            return -1
        return int(self.conf[i - 1:i + 2, j - 1:j + 2][g].max())

    def _near_straight(self, X, Y, h, a, margin=30):
        """The turn at angle a runs on cells drawn from farther (conf lower by >= margin) than a line
        that goes on straight ahead past a gap of <= 10 cm for >= 8 cm more: -> the angle to that
        straight line, else None."""
        turn = max(self._cell_conf(X + r * math.cos(h + a), Y + r * math.sin(h + a)) for r in (0.03, 0.04, 0.05))
        if turn < 0:
            return None
        c, s_ = math.cos(h), math.sin(h)
        for d in (0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.09, 0.10):
            for off in (0.0, -0.01, 0.01, -0.02, 0.02):
                px, py = X + d * c - off * s_, Y + d * s_ + off * c
                k = self._cell_conf(px, py)
                if k < 0 or k < turn + margin:
                    continue
                if all(self._cell_conf(px + e * c, py + e * s_) >= turn + margin for e in (0.04, 0.08)):
                    return math.atan2(off, d)
        return None

    def _t_bar(self, X, Y, h, side_l, side_r, straight=math.radians(140)):
        """Real-robot T check (with prefer_right / judge:right): a finish bar is one straight line,
        so its two arms point >= 150 deg apart, and neither arm is a small loop back here.
        ssd_04 2026-12-05: a trace started on the inside corner of a 3-way junction, heading
        diagonally, saw the two branches at +66 / -64 deg (130 deg apart) and called it a T.
        ssd_02: the teardrop neck (loop on one side) was taken for a T."""
        def apart(l, r):
            return abs(math.atan2(math.sin(l - r), math.cos(l - r)))
        # measured on a 7 cm ring: on the 3 cm ring a real bar 1-2 cm ahead shows its arms only
        # 100-160 deg apart (V2_03 2026-12-05: the finish T was refused and the robot drove past it);
        # at 7 cm a straight bar <= 2 cm ahead is >= 148 deg, the 3-way inside corner (ssd_04) has
        # its other arm at ~47 deg (ahead), not to the side
        ring = self._clusters(X, Y, h, 0.07)
        side_l = [a for a in ring if a >= math.radians(50)]
        side_r = [a for a in ring if a <= -math.radians(50)]
        if not side_l or not side_r or max(apart(l, r) for l in side_l for r in side_r) < straight:
            return False
        if self._loops_back(X, Y, h, min(side_l, key=abs)) or self._loops_back(X, Y, h, min(side_r, key=abs)):
            return False
        return True

    def _loops_back(self, X, Y, h, a, length=2.0, near=0.07, min_len=0.3):
        """Following the branch at angle a (relative to h) from (X, Y) comes back within `near` of
        (X, Y) after at least `min_len`: the branch is a small closed loop (teardrop)."""
        if getattr(self, '_in_loop_check', False):
            return False
        self._in_loop_check = True
        try:
            hh = h + a
            pts, _ = self.trace(X + 0.03 * math.cos(hh), Y + 0.03 * math.sin(hh), hh, length)
        finally:
            self._in_loop_check = False
        run = 0.0
        for i, ((x0, y0), (x1, y1)) in enumerate(zip(pts, pts[1:])):
            run += math.hypot(x1 - x0, y1 - y0)
            if run >= min_len and math.hypot(x1 - X, y1 - Y) < near:
                # a loop encloses area; a trace that turned round at a dead end and came back along
                # its own line encloses none (V3_07 66.4 s north 3-way: the straight arm runs 0.17 m,
                # hooks 0.3 m left to a dead end and the trace came back down the same line, 0.0007 m2
                # -> 'teardrop', the right branch was refused and the robot drove off the field)
                poly = [(X, Y)] + list(pts[:i + 2])
                area = 0.5 * abs(sum(xa * yb - xb * ya for (xa, ya), (xb, yb) in zip(poly, poly[1:] + poly[:1])))
                return area >= 0.005
        return False

    def _bridge(self, X, Y, h):
        """The line stops: look a little further ahead for its continuation (map gaps)."""
        for r in (0.045, 0.06, 0.075, 0.09):
            c = self._clusters(X, Y, h, r, _CONE)
            if c:
                a = min(c, key=abs)
                return X + r * math.cos(h + a), Y + r * math.sin(h + a), h + 0.5 * a
        return None

    def _probe_branch(self, X, Y, h, a, probe_len=0.80):
        """Trace a candidate branch from (X, Y) at angle h + a without recursing into 3-way
        decisions. Returns (length_m, end, dead) where dead is True when the branch ends at
        observed empty floor (confirmed dead-end inside the seen map)."""
        if getattr(self, '_in_loop_check', False):
            return 0.0, 'open', False
        self._in_loop_check = True
        try:
            hh = h + a
            pts, end = self.trace(X + 0.03 * math.cos(hh), Y + 0.03 * math.sin(hh), hh, probe_len)
        finally:
            self._in_loop_check = False
        plen = sum(math.hypot(b[0] - q[0], b[1] - q[1]) for q, b in zip(pts, pts[1:]))
        dead = False
        if end == 'open' and pts:
            ex, ey = pts[-1]
            if len(pts) >= 2:
                q = pts[-min(4, len(pts))]
                eh = math.atan2(ey - q[1], ex - q[0]) if math.hypot(ey - q[1], ex - q[0]) > 1e-4 else hh
            else:
                eh = hh
            c, s_ = math.cos(eh), math.sin(eh)
            seen_ahead = 0
            hit_ahead = False
            for d in (0.04, 0.06, 0.08):
                px, py = ex + d * c, ey + d * s_
                i, j = int(round(py / RES)) + C0, int(round(px / RES)) + C0
                if 0 <= i < SIZE and 0 <= j < SIZE and self.seen[i, j] > 0:
                    seen_ahead += 1
                for lat in (-0.015, 0.0, 0.015):
                    if self.hit(px - lat * s_, py + lat * c):
                        hit_ahead = True
                        break
            dead = (seen_ahead >= 2) and not hit_ahead
        return plen, end, dead

    def trace(self, X, Y, h, length=0.8, step=0.02):
        """Follow the line from (X, Y) with heading h.

        Returns (points, end) where end is 'open' (map ends / line not seen yet),
        't' (line ends in a T bar: the finish) or 'len' (requested length reached).
        At a crossing the straightest branch is taken.
        """
        pts = [(X, Y)]
        end = 'len'
        for _ in range(int(length / step)):
            cands = self._clusters(X, Y, h, 0.03)
            if not cands and WIDE_TURNS and self._bridge(X, Y, h) is None:
                # an acute corner: the line continues back to one side (120-150 deg)
                wide = self._clusters(X, Y, h, 0.03, _WIDE)
                if len(wide) == 1:
                    cands = wide
            if not cands:
                nxt = self._bridge(X, Y, h)
                if nxt is None:
                    end = 'open'
                    break
                X, Y, h = nxt
                pts.append((X, Y))
                continue
            fwd = [a for a in cands if abs(a) < math.radians(50)]
            side_l = [a for a in cands if a >= math.radians(50)]
            side_r = [a for a in cands if a <= -math.radians(50)]
            pref_r = getattr(self, 'prefer_right', False)
            auto_3 = getattr(self, 'auto_3way', False)
            chosen_t_arm = None
            if not fwd and side_l and side_r:
                # bar to both sides and nothing ahead: a T if the bar is long on both sides
                # (a blurred sharp corner is not) and nothing continues further on
                far = self._clusters(X, Y, h, 0.06)
                is_t = (any(a >= math.radians(50) for a in far) and any(a <= -math.radians(50) for a in far)
                        and self._bridge(X, Y, h) is None
                        and (not (pref_r or auto_3) or self._t_bar(X, Y, h, side_l, side_r)))
                if is_t and auto_3 and not getattr(self, '_in_loop_check', False):
                    # Head-on T-junction vs finish bar: a real finish bar has ~10 cm arms so
                    # neither arm passes _branch_runs (>= 20 cm). If an arm runs on as a real
                    # track while the other is a stub/dead-end, follow the live arm.
                    la = min(side_l, key=lambda c: abs(c - 0.5 * math.pi))
                    ra = min(side_r, key=lambda c: abs(c + 0.5 * math.pi))
                    runs_l = self._branch_runs(X, Y, h, la)
                    runs_r = self._branch_runs(X, Y, h, ra)
                    if runs_l and not runs_r:
                        chosen_t_arm = la
                    elif runs_r and not runs_l:
                        chosen_t_arm = ra
                    elif runs_l and runs_r:
                        len_l, _, dead_l = self._probe_branch(X, Y, h, la)
                        len_r, _, dead_r = self._probe_branch(X, Y, h, ra)
                        if dead_r and not dead_l:
                            chosen_t_arm = la
                        elif dead_l and not dead_r:
                            chosen_t_arm = ra
                        elif len_l >= len_r + 0.15:
                            chosen_t_arm = la
                        elif len_r >= len_l + 0.15:
                            chosen_t_arm = ra
                if is_t and chosen_t_arm is None:
                    end = 't'
                    break
            a = chosen_t_arm if chosen_t_arm is not None else min(cands, key=abs)
            if chosen_t_arm is None and abs(a) > math.radians(20) and (pref_r or auto_3) \
                    and not getattr(self, '_in_loop_check', False):
                # real field (judge:right / judge:auto3): do not turn onto a line drawn only from
                # far away when a line drawn from near goes on straight ahead past a short gap.
                st = self._near_straight(X, Y, h, a)
                if st is not None:
                    a = st
            if side_r and pref_r and not (fwd and side_l) \
                    and not getattr(self, '_in_loop_check', False):
                # 3-way junction (a crossing, line on both sides and ahead, is still passed
                # straight): take the right branch when it runs on as a line, not a short stub.
                # Set by the planner (judge:right); real field 2026-12-05: the straightest branch
                # curved left off the field at the 3-way where the track turns right.
                r = min(side_r, key=lambda c: abs(c + 0.5 * math.pi))
                others = [c for c in cands if c > -math.radians(50)]
                # ... unless the other way is a small loop back to this junction (a teardrop):
                # that is the track, the right branch is where it leaves after the loop
                # (ssd_02 2026-12-05: right preference skipped the teardrop)
                if self._branch_runs(X, Y, h, r) and not (
                        others and self._loops_back(X, Y, h, min(others, key=abs))):
                    a = r
            elif auto_3 and chosen_t_arm is None and fwd and (bool(side_l) ^ bool(side_r)) \
                    and not getattr(self, '_in_loop_check', False):
                # Direction-agnostic 3-way junction ('judge:auto3'): 4-way crossings (both sides
                # present) stay straight. At a 3-way with one side branch (left OR right), probe
                # straight vs side and turn onto the side branch when straight is a dead-end or
                # terminates short inside view while the side branch runs on (teardrop guarded).
                side_cands = side_l if side_l else side_r
                side_a = min(side_cands, key=lambda c: abs(abs(c) - 0.5 * math.pi))
                fwd_a = min(fwd, key=abs)
                if self._branch_runs(X, Y, h, side_a):
                    if self._loops_back(X, Y, h, fwd_a):
                        a = fwd_a
                    elif self._loops_back(X, Y, h, side_a):
                        a = side_a
                    else:
                        len_f, end_f, dead_f = self._probe_branch(X, Y, h, fwd_a)
                        len_s, _, dead_s = self._probe_branch(X, Y, h, side_a)
                        if dead_f and not dead_s:
                            a = side_a
                        elif dead_f and dead_s and len_s >= len_f + 0.15:
                            a = side_a
                        elif not dead_s and end_f == 'open' and len_f < 0.55 and len_s >= len_f + 0.20:
                            a = side_a
            h += 0.8 * a
            X += step * math.cos(h)
            Y += step * math.sin(h)
            c = self.snap(X, Y, 0.015)
            if c is not None:
                X, Y = 0.5 * (X + c[0]), 0.5 * (Y + c[1])
            pts.append((X, Y))
        return pts, end

    def local_endpoint(self, X, Y, heading, length=20.0, step=0.02):
        """The whole path ahead known from the map, and where / why it ends.

        Starts at the map line nearest (X, Y) (pose if none within 6 cm), follows it with trace().
        Returns dict(points, end, kind, length) with kind
          'finish'  the trace reached the T bar
          'len'     `length` metres are known ahead
          'unseen'  the line stops where the camera has not looked yet (not a dead end)
          'ends'    the line stops where the camera looked and saw nothing (end or a turn the trace could not take)
        """
        c = self.snap(X, Y, 0.06)
        sx, sy = (X, Y) if c is None else c
        pts, end = self.trace(sx, sy, heading, length, step)
        kind = {'t': 'finish', 'len': 'len'}.get(end)
        if kind is None:
            k = min(3, len(pts) - 1)
            h = math.atan2(pts[-1][1] - pts[-1 - k][1], pts[-1][0] - pts[-1 - k][0]) if k > 0 else heading
            ex, ey = pts[-1]
            ch, sh = math.cos(h), math.sin(h)
            d = np.arange(0.02, 0.0601, RES)[:, None]
            o = np.arange(-2, 3)[None, :] * RES
            i = np.rint((ey + d * sh + o * ch) / RES).astype(np.int64) + C0
            j = np.rint((ex + d * ch - o * sh) / RES).astype(np.int64) + C0
            ok = (i >= 0) & (i < SIZE) & (j >= 0) & (j < SIZE)
            ii, jj = i[ok], j[ok]
            known = (self.seen[ii, jj] > 0) | (self._layer()[ii, jj] > 0)
            kind = 'unseen' if known.size == 0 or known.mean() < 0.5 else 'ends'
        length_m = float(sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])))
        return dict(points=pts, end=pts[-1], kind=kind, length=length_m)
