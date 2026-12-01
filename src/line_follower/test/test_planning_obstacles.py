"""Obstacle memory and the detour around obstacles (planning/obstacles.py), and JudgePlanner use."""
import math

import numpy as np
import pytest

from line_follower.planning.obstacles import ObstacleMemory, avoid_path


def straight(length=1.6, step=0.02):
    return [(x, 0.0) for x in np.arange(0.0, length + 1e-9, step)]


def min_clearance(path, ox, oy):
    return min(math.hypot(x - ox, y - oy) for x, y in path)


def test_obstacle_on_the_line_is_passed_with_clearance_and_path_returns():
    path = straight()
    new, used = avoid_path(path, [(0.8, 0.0, 0.10)], robot_half=0.15, margin=0.03, front=0.10, tail=0.23)
    assert used == 1
    assert min_clearance(new, 0.8, 0.0) >= 0.10 + 0.15 + 0.03 - 1e-6
    # full offset from 10 cm before to 23 cm after the obstacle (nose / tail of the body)
    assert all(abs(y) >= 0.28 - 1e-6 for x, y in new if 0.8 - 0.2 <= x <= 0.8 + 0.33)
    assert max(abs(y) for _, y in new) <= 0.36 + 1e-9
    assert abs(new[0][1]) < 1e-6                      # starts on the line at the robot
    assert abs(new[-1][1]) < 1e-6                     # and is back on it after the obstacle


def test_obstacle_beside_the_line_pushes_the_path_away_only_as_needed():
    path = straight()
    new, used = avoid_path(path, [(0.8, 0.25, 0.08)], robot_half=0.15, margin=0.03)  # 25 cm left
    assert used == 1
    ys = [y for x, y in new if abs(x - 0.8) < 0.05]
    assert all(y < 0 for y in ys)                     # moved right, away from it
    assert min_clearance(new, 0.8, 0.25) >= 0.08 + 0.15 + 0.03 - 1e-6
    assert max(abs(y) for _, y in new) < 0.1          # a small shift, not a full detour


def test_far_or_behind_obstacles_change_nothing():
    path = straight()
    assert avoid_path(path, [(0.8, 0.6, 0.1)])[1] == 0     # far aside
    assert avoid_path(path, [(-0.9, 0.0, 0.1)])[1] == 0    # well behind the robot (body past it)
    assert avoid_path(path, [(2.5, 0.0, 0.1)])[1] == 0     # beyond the path end


def test_memory_merges_repeated_detections_and_converts_frames():
    m = ObstacleMemory()
    m.add_robot_frame([(1.0, 0.0, 0.1)], (0.0, 0.0, math.pi / 2), now=0.0)   # facing +y
    m.add_robot_frame([(0.9, 0.02, 0.1)], (0.0, 0.1, math.pi / 2), now=0.1)  # moved 10 cm
    assert len(m.items) == 1
    x, y, r, side = m.list()[0]
    assert abs(x) < 0.03 and abs(y - 1.0) < 0.03
    m.forget((0.0, 0.0, 0.0), now=100.0)
    assert m.list() == []


def test_bev_mask_blob_becomes_an_obstacle():
    pytest.importorskip('cv2')
    res, x_far, y_half = 0.005, 1.3, 0.8
    mask = np.zeros((198, 320), np.uint8)
    r0 = int((x_far - 0.9) / res)                     # 0.9 m ahead
    c0 = int((y_half - 0.0) / res)                    # on the centre line
    mask[r0 - 10:r0 + 10, c0 - 10:c0 + 10] = 255
    m = ObstacleMemory()
    m.add_bev_mask(mask, (0.0, 0.0, 0.0), 0.0, x_far, y_half, res)
    (x, y, r, side), = m.list()
    assert abs(x - 0.9) < 0.02 and abs(y) < 0.02 and 0.05 < r < 0.1


def test_judge_detours_and_keeps_the_map_path_as_memory():
    pytest.importorskip('cv2')
    from line_follower.line_map import C0, RES, LineMap
    from line_follower.node_core import Frames
    from line_follower.planning.judge import JudgePlanner

    class Node(Frames):
        def __init__(self):
            self.map = LineMap()
            self.pose = (0.0, 0.0, 0.0)
            self.travel = 2.0
            self.path, self.path_end, self.t_point = [], 'open', None
            self.restorer = None
            self.controller = None
            self.last_observation = None
            self.logger = type('L', (), {'info': lambda *a: None})()
            self.params = {'restore_replace': False, 'relink_radius': 0.0, 'restore_mode': 'path',
                           'finish_min_dist': 10.0}

        def has_parameter(self, name):
            return False

        def get_logger(self):
            return self.logger

        def get_parameter(self, name):
            class P:
                pass
            p = P()
            p.value = self.params[name]
            return p

    node = Node()
    m = node.map
    i = C0
    m.grid[i - 2:i + 3, C0:C0 + int(1.8 / RES)] = 255      # a straight line along +x
    m.seen[i - 120:i + 121, C0 - 40:C0 + int(1.8 / RES)] = 255
    j = JudgePlanner(node, off='noround')
    j.obs.add_robot_frame([(0.8, 0.0, 0.1)], node.pose, now=time_now())
    j.replan()
    assert j.n_avoid == 1 and j._raw_path is not None
    assert max(abs(y) for _, y in node.path) > 0.25          # the published path detours
    assert max(abs(y) for _, y in j._raw_path) < 0.02        # the remembered one stays on the line


def time_now():
    import time
    return time.monotonic()


def test_offset_kept_while_the_tail_passes_an_obstacle_behind_the_axle():
    """Box 10 cm behind the axle (the body reaches 25 cm back): the path still starts offset."""
    path = straight(1.0)
    new, used = avoid_path(path, [(-0.10, 0.0, 0.10)], tail=0.25)
    assert used == 1 and abs(new[0][1]) > 0.2
    assert avoid_path(path, [(-0.8, 0.0, 0.10)], tail=0.25)[1] == 0   # whole body past it


def test_chosen_side_is_kept():
    """A box on the line: once the detour went left it stays left, even if the box now looks a
    little left of the path (which alone would send the path right)."""
    path = straight()
    new, used, sides = avoid_path(path, [(0.8, 0.0, 0.1, 0)], return_sides=True)
    assert sides == [1] and max(y for _, y in new) > 0.2
    new2, _, sides2 = avoid_path(path, [(0.8, 0.04, 0.1, 1)], return_sides=True)
    assert sides2 == [1] and max(y for _, y in new2) > 0.3
