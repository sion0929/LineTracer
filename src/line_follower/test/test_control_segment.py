"""Control phase 5 (control/segment.py): long-chord speed law and vertex turns, all off by default.

  * speed_law 'seg' ignores mm path wobble on a straight (rule.py's 6 cm chords read 2 mm as kappa ~1 1/m)
    but still brakes for a 90 deg vertex, also when the vertex is closer than one chord;
  * find_vertex finds sharp and 5 cm-rounded corners, not the r 0.1 m loop nor a straight running into the
    r 0.09 m teardrop arc nor the finish T bar (both legs straight, the outgoing one >= 0.15 m);
  * fold_cut cuts a path that turns back on itself at the fold, never a 90 deg corner or the loop arc;
    find_vertex does not take such a fold (turn > 120 deg) for a corner;
  * a right branch shown for a few frames at a crossing (the path then goes straight on) is not turned
    on: at the turn point the current path must still run the remembered outgoing way near V, which it
    also does when the planner draws the outgoing leg 6 cm off V (sim nm2 C1);
  * lookahead_kappa: curve_kappa reads the r 0.09 m loop (11 1/m), not a vertex; with it pure pursuit
    cuts less into the loop on the way in from the straight;
  * defaults (speed_law curv, vertex_turn off) give exactly the old commands;
  * vertex_turn pivot: a unicycle driven by the controller up a straight into a right-angle corner stops
    with the axle on the vertex, turns on the spot and leaves along the outgoing leg.
"""
import math
from types import SimpleNamespace

import numpy as np

from line_follower.control.segment import curve_kappa, find_vertex, fold_cut, seg_vlim

BASE = dict(v_max=0.25, v_min=0.06, a_lat=0.05, a_dec=0.3, a_acc=0.6, omega_max=3.0,
            speed_profile=[0.0], v_hill=0.30, lookahead_min=0.10, lookahead_gain=0.30,
            pid_kp=0.0, pid_ki=0.0, pid_kd=0.0, sharp_turn_v=0.06, wheel_limit=0.24,
            speed_law='curv', speed_chord=0.12, speed_kdead=0.6, speed_hold_s=0.15,
            vertex_turn='off', vertex_min_deg=60.0, vertex_chord=0.08, vertex_stop_off=0.0, vertex_radius=0.05,
            vertex_v=0.08, vertex_w=1.5, vertex_exit_deg=6.0, vertex_lookahead=0.05, vertex_engage=0.35)


def corner_path(d, step=0.02, leg=0.6, turn=-1):
    """straight +x for d, then a right (turn -1) / left (+1) 90 deg leg; robot frame."""
    pts = [(x, 0.0) for x in np.arange(0.0, d, step)] + [(d, 0.0)]
    pts += [(d, turn * y) for y in np.arange(step, leg, step)]
    return pts


def test_seg_ignores_mm_wobble_on_straights():
    rng = np.random.default_rng(1)
    for sigma in (0.001, 0.002, 0.003):
        lims = []
        for _ in range(200):
            p = [(0.02 + 0.02 * k, float(rng.normal(0.0, sigma))) for k in range(50)]
            lims.append(seg_vlim(p, 0.25, 0.06, 0.05, 0.3)[0])
        assert np.mean(np.array(lims) < 0.22) < 0.02, sigma


def test_seg_brakes_for_a_vertex_near_and_at_the_robot():
    for d, vmax in ((0.15, 0.08), (0.08, 0.09), (0.0, 0.07)):
        v, _, _ = seg_vlim(corner_path(d), 0.25, 0.06, 0.05, 0.3)
        assert v <= vmax, (d, v)
    v, _, _ = seg_vlim(corner_path(0.8), 0.25, 0.06, 0.05, 0.3)
    assert v > 0.24                         # 0.8 m away: no braking yet (needs ~0.2 m)


def test_find_vertex_sharp_rounded_not_loop():
    f = find_vertex(corner_path(0.4))
    assert f is not None and abs(f[0][0] - 0.4) < 0.01 and abs(f[0][1]) < 0.01
    assert abs(math.degrees(f[3]) + 90.0) < 3.0
    pts = [(x, 0.0) for x in np.arange(0.0, 0.35, 0.02)]
    pts += [(0.35 + 0.05 * math.sin(a), 0.05 - 0.05 * math.cos(a)) for a in np.linspace(0, math.pi / 2, 8)]
    pts += [(0.4, y) for y in np.arange(0.07, 0.5, 0.02)]
    f = find_vertex(pts)
    assert f is not None and abs(f[0][0] - 0.4) < 0.015 and abs(f[0][1]) < 0.015
    loop = [(0.1 * math.sin(a), 0.1 - 0.1 * math.cos(a)) for a in np.arange(0.0, 4.0, 0.2)]
    assert find_vertex(loop) is None


class Clock:
    def __init__(self):
        self.t = 100.0

    def now(self):
        return SimpleNamespace(nanoseconds=int(self.t * 1e9))


def make(params, pose=(0.0, 0.0, 0.0)):
    from line_follower.control.rule import RuleController
    clock = Clock()
    node = SimpleNamespace(travel=1.0, pitch_f=0.0, t_point=None, path_end='len', v_cmd=0.0, w_cmd=0.0,
                           pose=pose, last_turn=1.0,
                           get_parameter=lambda k: SimpleNamespace(value=params[k]),
                           get_clock=lambda: clock, get_logger=lambda: SimpleNamespace(
                               info=lambda *a, **k: None, warning=lambda *a, **k: None))
    return RuleController(node), node, clock


def to_robot(pts, pose):
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(c * (x - px) + s * (y - py), -s * (x - px) + c * (y - py)) for x, y in pts]


WORLD = [(x, 0.0) for x in np.arange(-1.0, 1.0, 0.02)] + [(1.0, -y) for y in np.arange(0.0, 3.0, 0.02)]


def path_ahead(pose):
    """World corner (straight y = 0 to (1, 0), then south) as the planner would hand it: from the point
    nearest the robot on, robot frame."""
    rp = to_robot(WORLD, pose)
    k = min(range(len(rp)), key=lambda i: rp[i][0] ** 2 + rp[i][1] ** 2)
    return rp[k:k + 60]


def run(params, t_end=12.0, dt=0.02):
    ctl, node, clock = make(params, pose=(0.0, 0.0, 0.0))
    x, y, th = 0.0, 0.0, 0.0
    log = []
    for _ in range(int(t_end / dt)):
        node.pose = (x, y, th)
        v, w = ctl.compute(path_ahead(node.pose), dt)
        node.v_cmd, node.w_cmd = v, w
        x += v * dt * math.cos(th)
        y += v * dt * math.sin(th)
        th += w * dt
        clock.t += dt
        log.append((x, y, th, v, w))
    return np.array(log)


def test_defaults_are_the_old_controller():
    old = {k: v for k, v in BASE.items()
           if k not in ('speed_law', 'speed_chord', 'speed_kdead', 'speed_hold_s') and not k.startswith('vertex_')}
    a = run(dict(BASE), t_end=6.0)
    b = run(old, t_end=6.0)                 # parameters not declared at all (older node)
    assert np.allclose(a, b)


def test_pivot_turns_on_the_vertex_and_leaves_on_the_outgoing_leg():
    p = dict(BASE, vertex_turn='pivot')
    log = run(p, t_end=10.0)
    x, y, th = log[:, 0], log[:, 1], log[:, 2]
    # stopped turning on the spot near the vertex
    spot = (np.abs(log[:, 3]) < 1e-6) & (np.abs(log[:, 4]) > 0.3)
    assert spot.sum() > 10
    assert np.all(np.hypot(x[spot] - 1.0, y[spot]) < 0.02)
    # afterwards on the south leg, heading south
    assert y[-1] < -0.3 and abs(x[-1] - 1.0) < 0.015 and abs(th[-1] + math.pi / 2) < 0.1


def test_plain_pursuit_cuts_the_corner_pivot_does_not():
    cut = []
    for mode in ('off', 'pivot'):
        log = run(dict(BASE, vertex_turn=mode), t_end=10.0)
        # bisector offset of the axle at the corner (+ = inside, i.e. towards (x < 1, y < 0))
        q = ((1.0 - log[:, 0]) + (0.0 - log[:, 1])) / math.sqrt(2.0)
        on_bis = np.abs((log[:, 0] - 1.0) - log[:, 1]) < 0.01
        cut.append(q[on_bis].max() if on_bis.any() else 0.0)
    assert cut[0] > 0.02                    # pure pursuit (lookahead 0.10 + 0.3 v) cuts inside
    assert cut[1] < 0.01


def test_find_vertex_not_on_a_straight_into_the_loop_arc():
    pts = [(x, 0.0) for x in np.arange(0.0, 0.40, 0.02)]
    pts += [(0.40 + 0.09 * math.sin(a), -0.09 + 0.09 * math.cos(a)) for a in np.arange(0.2, 4.5, 0.2)]
    assert find_vertex(pts) is None


def test_fold_cut_cuts_a_u_turn_not_a_corner_or_the_loop():
    out = [(x, 0.0) for x in np.arange(0.0, 0.50, 0.02)] + [(0.50, 0.0)]
    back = [(x, 0.012) for x in np.arange(0.49, 0.20, -0.02)]
    k = fold_cut(out + back)
    assert k is not None and abs(out[min(k, len(out) - 1)][0] - 0.50) < 0.03, k
    assert fold_cut(corner_path(0.4)) is None
    arc = [(x, 0.0) for x in np.arange(0.0, 0.30, 0.02)]
    arc += [(0.30 + 0.09 * math.sin(a), -0.09 + 0.09 * math.cos(a)) for a in np.arange(0.2, 5.0, 0.2)]
    assert fold_cut(arc) is None


def test_find_vertex_not_on_a_fold():
    out = [(x, 0.0) for x in np.arange(0.0, 0.40, 0.02)] + [(0.40, 0.0)]
    for dy in (-0.012, 0.03, 0.06):           # U-turn back over itself / a hairpin 3-6 cm wide
        back = [(0.40, dy)] + [(x, dy) for x in np.arange(0.38, 0.0, -0.02)]
        assert find_vertex(out + back) is None, dy


def test_curve_kappa_reads_the_loop_not_a_vertex():
    loop = [(0.09 * math.sin(a), 0.09 - 0.09 * math.cos(a)) for a in np.arange(0.0, 4.0, 0.1)]
    assert abs(curve_kappa(loop) - 11.1) < 0.5
    for d in (0.0, 0.03, 0.06, 0.09, 0.12, 0.2):
        assert curve_kappa(corner_path(d, step=0.01)) < 1.0, d


def run_loop(params, t_end=20.0, dt=0.02):
    """Straight y = 0 into a clockwise r 0.09 m loop (centre (0, -0.09)), 3 turns; returns the robot's
    distance from the loop centre while it is on the loop."""
    world = [(x, 0.0) for x in np.arange(-0.6, 0.0, 0.01)]
    world += [(0.09 * math.sin(a), -0.09 + 0.09 * math.cos(a)) for a in np.arange(0.0, 6.0 * math.pi, 0.01 / 0.09)]
    ctl, node, clock = make(params, pose=(-0.5, 0.0, 0.0))
    x, y, th, k0 = -0.5, 0.0, 0.0, 0
    r = []
    for _ in range(int(t_end / dt)):
        node.pose = (x, y, th)
        rp = to_robot(world, node.pose)
        win = range(k0, min(len(rp), k0 + 30))          # follow the path index forward (the loop overlaps)
        k0 = min(win, key=lambda i: rp[i][0] ** 2 + rp[i][1] ** 2)
        if k0 > len(world) - 40:
            break
        v, w = ctl.compute(rp[k0:k0 + 60], dt)
        node.v_cmd, node.w_cmd = v, w
        x += v * dt * math.cos(th)
        y += v * dt * math.sin(th)
        th += w * dt
        clock.t += dt
        if k0 > 60 + 20:                                 # on the loop, past its first 0.2 m
            r.append(math.hypot(x, y + 0.09))
    return np.array(r)


def test_lookahead_kappa_stays_on_the_loop():
    plain = run_loop(dict(BASE, v_max=0.15))
    short = run_loop(dict(BASE, v_max=0.15, lookahead_kappa=0.6))
    assert len(plain) > 50 and len(short) > 50
    # steady state on the circle is the same (pure pursuit with the robot on the arc draws the arc);
    # the entry from the straight cuts inside: p10 of the radius 0.057 m plain, 0.071 m with the option
    assert abs(np.median(plain) - 0.09) < 0.005 and abs(np.median(short) - 0.09) < 0.005
    assert np.percentile(plain, 10) < 0.062
    assert np.percentile(short, 10) > 0.066 and short.max() < 0.1


def test_branch_shown_briefly_at_a_crossing_is_not_turned_on():
    straight = [(x, 0.0) for x in np.arange(-1.0, 3.0, 0.02)]
    right = [(x, 0.0) for x in np.arange(-1.0, 1.0, 0.02)] + [(1.0, -y) for y in np.arange(0.0, 3.0, 0.02)]
    for mode in ('arc', 'pivot'):
        ctl, node, clock = make(dict(BASE, vertex_turn=mode), pose=(0.0, 0.0, 0.0))
        x, y, th, y_max = 0.0, 0.0, 0.0, 0.0
        for i in range(int(10.0 / 0.02)):
            node.pose = (x, y, th)
            world = right if 0.72 <= x < 0.86 else straight      # the right branch shown 0.28-0.14 m before
            rp = to_robot(world, node.pose)
            k = min(range(len(rp)), key=lambda j: rp[j][0] ** 2 + rp[j][1] ** 2)
            v, w = ctl.compute(rp[k:k + 60], 0.02)
            node.v_cmd, node.w_cmd = v, w
            x += v * 0.02 * math.cos(th)
            y += v * 0.02 * math.sin(th)
            th += w * 0.02
            clock.t += 0.02
            y_max = max(y_max, abs(y))
        # without the check: an arc turn of -90 deg at the crossing, 6 cm off the line before pursuit
        # brings the robot back
        assert x > 1.5 and y_max < 0.01, (mode, x, y_max)


def test_corner_drawn_a_few_cm_off_the_remembered_vertex_is_still_turned_on():
    """sim nm2 seed 4 C1: near the corner the planner drew the outgoing leg from the robot's position,
    6 cm before the remembered V; that is still the corner (a 3 cm position check dropped it)."""
    from line_follower.control.rule import RuleController
    from line_follower.control.segment import VertexTurn
    ctl = RuleController.__new__(RuleController)
    ctl.vt = VertexTurn()
    ctl.vt.mem = dict(V=(0.06, 0.0), hin=0.0, hout=math.radians(88.0), turn=math.radians(88.0))
    shifted = [(-0.02, 0.0), (0.0, 0.0)] + [(0.0 + 0.001 * k, 0.02 * k) for k in range(1, 30)]
    assert ctl._path_turns_at(shifted, (0.0, 0.0, 0.0))
    straight = [(0.02 * k, 0.0) for k in range(-2, 40)]
    assert not ctl._path_turns_at(straight, (0.0, 0.0, 0.0))
    other = [(0.02 * k, 0.0) for k in range(-2, 4)] + [(0.06, -0.02 * k) for k in range(1, 30)]
    assert not ctl._path_turns_at(other, (0.0, 0.0, 0.0))


def test_outgoing_way_reached_only_after_the_loop_is_not_a_turn_here():
    """sim c5ax nm0 (odom drift) 65.3-69.3 s: one path showed stem -> west at the teardrop neck; the next
    ones went round the loop (no vertex) and only then west past the neck. At V the remembered west turn
    passed the check on the path's exit leg 0.5 m further on and skipped the loop (arc turn -92 deg)."""
    from line_follower.control.rule import RuleController
    from line_follower.control.segment import VertexTurn
    ctl = RuleController.__new__(RuleController)
    ctl.vt = VertexTurn()
    ctl.vt.mem = dict(V=(0.055, 0.0), hin=0.0, hout=math.radians(-92.0), turn=math.radians(-92.0))
    c, r = (0.16, 0.08), 0.10                       # clockwise loop on the left, robot frame (sim path 69.0 s)
    loop = [(-0.02, 0.0), (0.0, 0.0), (0.03, 0.02)]
    loop += [(c[0] + r * math.cos(a), c[1] + r * math.sin(a)) for a in np.arange(math.pi, -0.6 * math.pi, -0.1)]
    loop += [(0.07, -0.02 - 0.02 * k) for k in range(15)]
    assert not ctl._path_turns_at(loop, (0.0, 0.0, 0.0))
    # the same exit drawn straight from the robot is the turn
    direct = [(-0.02, 0.0), (0.0, 0.0), (0.03, 0.0), (0.06, 0.0)] + [(0.06, -0.02 * k) for k in range(1, 15)]
    assert ctl._path_turns_at(direct, (0.0, 0.0, 0.0))
    # a corner 0.3 m ahead (V remembered there) is still the turn
    ctl.vt.mem = dict(V=(0.30, 0.0), hin=0.0, hout=math.radians(-90.0), turn=math.radians(-90.0))
    assert ctl._path_turns_at(corner_path(0.30), (0.0, 0.0, 0.0))


def test_finish_bar_is_not_an_outgoing_leg():
    for turn in (-1, 1):
        # half bar 0.10 m + half tape 0.01 m and a little map smear: 0.13 m (leg_min 0.10 took it)
        bar = [(x, 0.0) for x in np.arange(0.0, 0.40, 0.02)] + [(0.40, turn * y) for y in np.arange(0.0, 0.131, 0.01)]
        assert find_vertex(bar) is None, turn
    assert find_vertex(corner_path(0.4, leg=0.2)) is not None       # a real corner, 0.2 m of its leg seen
