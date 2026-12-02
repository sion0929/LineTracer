"""Camera obstacle detector (perception/obstacle.py) and the map's obstacle layer."""
import math

import cv2
import numpy as np

from line_follower import vision
from line_follower.line_map import LineMap
from line_follower.perception import obstacle as OB

REST = math.radians(0.33)
MAT = (205, 222, 228)        # BGR beige


def ground_px(x, y):
    u, v = vision.ground_to_image(x, y, REST)
    return int(round(float(u))), int(round(float(v)))


def scene(box=None):
    img = np.full((vision.H, vision.W, 3), MAT, np.uint8)
    img[:int(vision.ground_to_image(30.0, 0.0, REST)[1])] = (170, 170, 170)      # wall above the horizon
    # a 2 cm line straight ahead and a 2 cm line across at 1.25 m (far, blurred: not a box)
    pts = [ground_px(0.3, 0.01), ground_px(1.3, 0.01), ground_px(1.3, -0.01), ground_px(0.3, -0.01)]
    cv2.fillPoly(img, [np.array(pts, np.int32)], (30, 30, 30))
    pts = [ground_px(1.24, 0.6), ground_px(1.26, 0.6), ground_px(1.26, -0.6), ground_px(1.24, -0.6)]
    cv2.fillPoly(img, [np.array(pts, np.int32)], (30, 30, 30))
    if box is not None:
        x, y, w = box          # front face at x [m], centre y, width w; taller than the camera
        (ul, vb), (ur, _) = ground_px(x, y + w / 2), ground_px(x, y - w / 2)
        cv2.rectangle(img, (ul, 0), (ur, vb), (60, 90, 160), -1)
    return cv2.GaussianBlur(img, (3, 3), 0)


def valid_mask():
    _, valid = vision.bev_warp(np.zeros((vision.H, vision.W), np.uint8), REST)
    return valid


def test_no_box_on_plain_mat_with_lines():
    obst, occl, boxes = OB.detect(scene(), valid_mask(), REST, vision.X_FAR)
    assert boxes == []
    assert not obst.any() and not occl.any()


def test_box_found_with_its_front_face_and_hidden_ground():
    obst, occl, boxes = OB.detect(scene((0.7, 0.15, 0.15)), valid_mask(), REST, vision.X_FAR)
    assert len(boxes) == 1
    b = boxes[0]
    assert abs(b['near'] - math.hypot(0.7 - vision.CAM_X, 0.15)) < 0.05
    rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
    xr, yr = vision.bev_to_robot(cols + 0.5, rows + 0.5)
    ob = obst > 0
    assert xr[ob].min() > 0.64 and abs(yr[ob].mean() - 0.15) < 0.05
    # ground behind the box (further along the same rays) is hidden, the line ahead of it is not
    assert (occl > 0)[(xr > 1.0) & (np.abs(yr - 0.15 * xr / 0.7) < 0.02)].all()
    assert not (occl > 0)[(xr < 0.6) & (np.abs(yr) < 0.02)].any()


def test_map_obstacle_layer_written_and_cleared():
    m = LineMap()
    valid = valid_mask()
    obst = np.zeros_like(valid)
    rows, cols = np.mgrid[0:vision.BH, 0:vision.BW]
    xr, yr = vision.bev_to_robot(cols + 0.5, rows + 0.5)
    obst[(np.abs(xr - 0.8) < 0.05) & (np.abs(yr) < 0.05)] = 255
    m.update_obstacles(obst, valid, (0.0, 0.0, 0.0))
    assert m.obstacle_at(0.8, 0.0) and not m.obstacle_at(0.5, 0.0, 0.02)
    m.update_obstacles(np.zeros_like(valid), valid, (0.0, 0.0, 0.0))     # box gone: open ground seen
    assert not m.obstacle_at(0.8, 0.0, 0.01)
