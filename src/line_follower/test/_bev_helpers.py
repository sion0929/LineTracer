"""BEV mask helpers shared by the map tests (no ROS)."""
import numpy as np

from line_follower import vision
from line_follower.line_map import C0, RES


def _seg_dist(X, Y, ax, ay, bx, by):
    ux, uy = bx - ax, by - ay
    L2 = ux * ux + uy * uy
    t = np.clip(((X - ax) * ux + (Y - ay) * uy) / L2, 0.0, 1.0)
    return np.hypot(X - ax - t * ux, Y - ay - t * uy)


def bev_masks(segments=(), valid_half=None):
    """BEV line / valid masks; segments are (x0, y0, x1, y1, half_width) in the robot frame."""
    rows, cols = np.arange(vision.BH), np.arange(vision.BW)
    xs = vision.X_FAR - (rows[:, None] + 0.5) * vision.RES + 0.0 * cols[None, :]
    ys = vision.Y_HALF - (cols[None, :] + 0.5) * vision.RES + 0.0 * rows[:, None]
    line = np.zeros(xs.shape, np.uint8)
    for x0, y0, x1, y1, w in segments:
        line[_seg_dist(xs, ys, x0, y0, x1, y1) < w] = 255
    if valid_half is None:
        valid = np.full(xs.shape, 255, np.uint8)
    else:
        valid = (np.abs(ys) <= valid_half).astype(np.uint8) * 255
    line &= valid
    return line, valid


def cell(arr, x, y, r=2):
    """Max of arr in a small window around the map cell (odom x, y)."""
    i = int(round(y / RES)) + C0
    j = int(round(x / RES)) + C0
    return int(arr[i - r:i + r + 1, j - r:j + r + 1].max())
