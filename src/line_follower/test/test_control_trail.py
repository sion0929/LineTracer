"""RuleController: the lookahead never targets path points the robot already passed or drove over,
and a stale pose stops the robot (a stale path alone does not: the remembered path is followed).

Cases come from the 2026-12-05 real-robot bags (man_03 t 45.5 s, man_08 t 61.5 / 72.9 / 67.1 s):
  * after a corner the path still starts 12-18 cm BEHIND the axle (prune keeps the points because the
    path's first segment runs sideways); the old target was the first point >= lookahead away, i.e.
    that point behind, so the robot spun round on the spot (w = 3 rad/s, alpha 160 deg);
  * planning sent a path back along the trail the robot had just driven (92-100 % on the trail) and
    control turned round and drove it;
  * the pose froze 2.8 s with the camera and control drove on at 0.15 m/s on the frozen pose.
"""
import math
from types import SimpleNamespace

import pytest

PARAMS = dict(v_max=0.15, v_min=0.06, a_lat=0.05, a_dec=0.3, a_acc=0.6, omega_max=3.0,
              speed_profile=[0.0], v_hill=0.30, lookahead_min=0.10, lookahead_gain=0.30,
              pid_kp=0.0, pid_ki=0.0, pid_kd=0.0, sharp_turn_v=0.06)


class Clock:
    def __init__(self):
        self.t = 100.0

    def now(self):
        return SimpleNamespace(nanoseconds=int(self.t * 1e9))


def make(pose=(0.0, 0.0, 0.0)):
    from line_follower.control.rule import RuleController
    clock = Clock()
    node = SimpleNamespace(travel=1.0, pitch_f=0.0, t_point=None, path_end='len', v_cmd=0.15, w_cmd=0.0,
                           pose=pose, last_turn=1.0,
                           get_parameter=lambda k: SimpleNamespace(value=PARAMS[k]),
                           get_clock=lambda: clock)
    return RuleController(node), node, clock


def to_robot(pts, pose):
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(c * (x - px) + s * (y - py), -s * (x - px) + c * (y - py)) for x, y in pts]


def drive_straight(ctl, node, clock, x0=-1.0, x1=0.0, step=0.02):
    """Drive the robot along y = 0 from x0 to x1 (heading +x) with a straight path ahead, so the
    controller remembers that trail."""
    x = x0
    while x <= x1 + 1e-9:
        node.pose = (x, 0.0, 0.0)
        path = [(x + 0.02 * k, 0.0) for k in range(0, 50)]
        ctl.compute(to_robot(path, node.pose), 0.02)
        clock.t += 0.02
        x += step


def test_passed_points_behind_are_not_the_target():
    """man_03 t 45.5: the path starts 18 cm behind, runs under the axle and on ahead."""
    ctl, node, clock = make()
    drive_straight(ctl, node, clock, x0=-0.6, x1=0.0)
    behind = [(-0.18 + 0.02 * k, 0.06 - 0.007 * k) for k in range(9)]       # passed corner section
    ahead = [(0.02 * k, 0.0) for k in range(0, 40)]
    v, w = ctl.compute(behind + ahead, 0.02)
    assert abs(w) < 0.5                     # old code: alpha ~160 deg -> w = 3.0 on the spot
    assert v > PARAMS['sharp_turn_v']


def test_corner_just_overshot_still_turns():
    """3 cm past a right-angle corner the path goes sideways: that is not a passed path, turn right."""
    ctl, node, clock = make()
    drive_straight(ctl, node, clock, x0=-0.6, x1=0.0)
    rp = [(-0.03, -0.02 * k) for k in range(0, 40)]
    v, w = ctl.compute(rp, 0.02)
    assert w < -1.0                         # turns right toward the new leg
    assert v <= PARAMS['sharp_turn_v'] + 1e-9


def test_path_back_over_the_driven_trail_is_refused_then_searched_then_followed():
    """man_08 t 72.9: the whole path runs back along the trail just driven."""
    from line_follower.control.rule import RuleController as RC
    ctl, node, clock = make()
    drive_straight(ctl, node, clock, x0=-1.0, x1=0.0)
    back = [(-0.20 - 0.02 * k, 0.01) for k in range(0, 40)]                 # odom = robot frame here
    v, w = ctl.compute(back, 0.02)
    assert (v, w) == (0.0, 0.0)             # first: stand still (old code: spin round, w 3.0)
    t = 0.02
    while t < RC.REFUSE_HOLD + 0.05:
        v, w = ctl.compute(back, 0.02)
        t += 0.02
    assert v == 0.0 and abs(w) == pytest.approx(RC.REFUSE_TURN)   # then: search on the spot
    while t < RC.REFUSE_MAX + 0.05:
        v, w = ctl.compute(back, 0.02)
        t += 0.02
    assert abs(w) > RC.REFUSE_TURN          # dead end after REFUSE_MAX: follow the path after all


def test_path_starting_far_back_on_the_trail_continues_ahead():
    """man_08 t 72.85: after a camera stall the path started 0.7 m back along the trail, ran under the
    robot and on ahead; the old target was the trail point behind (turn round, w -3)."""
    ctl, node, clock = make()
    drive_straight(ctl, node, clock, x0=-1.0, x1=0.0)
    rp = [(-0.70 + 0.02 * k, 0.01) for k in range(0, 50)]                 # -0.70 .. +0.28 m
    v, w = ctl.compute(rp, 0.02)
    assert abs(w) < 0.5
    assert v > PARAMS['sharp_turn_v']


def test_forward_path_after_refusal_is_taken_at_once():
    from line_follower.control.rule import RuleController as RC
    ctl, node, clock = make()
    drive_straight(ctl, node, clock, x0=-1.0, x1=0.0)
    back = [(-0.20 - 0.02 * k, 0.01) for k in range(0, 40)]
    for _ in range(int(RC.REFUSE_HOLD / 0.02) + 5):
        ctl.compute(back, 0.02)
    left = [(0.0, 0.02 * k) for k in range(0, 40)]                           # a branch to the left
    v, w = ctl.compute(left, 0.02)
    assert w > 1.0                          # turns into the new branch, no refusal left over


def test_straight_following_is_unchanged():
    from line_follower.control.rule import RuleController
    ctl, node, clock = make()
    drive_straight(ctl, node, clock, x0=-0.6, x1=0.0)
    rp = [(0.02 * k, 0.02 + 0.001 * k) for k in range(0, 40)]
    v_new, w_new = ctl.compute(rp, 0.02)
    plain = RuleController(SimpleNamespace(travel=1.0, pitch_f=0.0, t_point=None, path_end='len',
                                           v_cmd=0.15, w_cmd=0.0,
                                           get_parameter=lambda k: SimpleNamespace(value=PARAMS[k])))
    v_old, w_old = plain.compute(rp, 0.02)  # no pose / clock: the original algorithm
    assert v_new == pytest.approx(v_old)
    assert w_new == pytest.approx(w_old)


def test_stale_path_keeps_following_the_remembered_path():
    """bag claude_jetson_repair_3 47.4 s: the camera stalled 8.2 s while odometry kept coming; the
    remembered path ahead is still followed (as before), not a stop."""
    from line_follower.control.rule import RuleController as RC
    ctl, node, clock = make()
    rp = [(0.02 * k, 0.0) for k in range(1, 40)]
    node.path_rx = node.pose_rx = clock.t
    clock.t += RC.PATH_STALE + 2.0
    node.pose_rx = clock.t                  # odometry is live
    v, w = ctl.compute(rp, 0.02)
    assert v > 0.0


def test_stale_pose_stops():
    """man_08 58.7 s: the pose froze 2.8 s together with the camera; driving on a frozen pose
    overshot a corner."""
    from line_follower.control.rule import RuleController as RC
    ctl, node, clock = make()
    rp = [(0.02 * k, 0.0) for k in range(1, 40)]
    node.path_rx = node.pose_rx = clock.t
    assert ctl.compute(rp, 0.02)[0] > 0.0
    clock.t += RC.POSE_TIMEOUT + 0.1
    assert ctl.compute(rp, 0.02) == (0.0, 0.0)
    node.pose_rx = clock.t                  # pose back: drive again
    assert ctl.compute(rp, 0.02)[0] > 0.0
