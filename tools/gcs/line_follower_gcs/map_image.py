"""OccupancyGrid -> RGBA pixels for the map panel (numpy only; Qt wraps the bytes)."""
import numpy as np

OCCUPIED = (232, 240, 255, 255)     # line: bright on the dark panel
FREE = (70, 96, 130, 70)            # seen, no line: faint
UNKNOWN = (0, 0, 0, 0)              # never seen: transparent


def grid_to_rgba(data, width, height):
    """int8 OccupancyGrid data (row 0 = lowest y, columns along +x) -> (height, width, 4) uint8,
    image row 0 = highest y (screen top), so +x is right and +y is up."""
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    rgba = np.zeros((height, width, 4), np.uint8)
    rgba[grid >= 0] = FREE
    rgba[grid >= 50] = OCCUPIED
    return np.ascontiguousarray(rgba[::-1])


def grid_extent(info):
    """(x0, y0, x1, y1) of the grid in odom [m]; the grid frame is odom with an unrotated origin."""
    x0, y0 = info.origin.position.x, info.origin.position.y
    return x0, y0, x0 + info.width*info.resolution, y0 + info.height*info.resolution
