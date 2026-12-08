"""Phase 5 output shaping (planning/shape.py, 'judge:straight' / 'judge:vertex').

Pure-function tests (straight runs projected, loop arcs untouched, 90 deg +- tol corners -> vertex, loops
never a vertex) and planner tests: decisions bit-identical with shaping on (raw path), and the FK kink
guard (_clean_leading_kink, first 0.12 m) never removes an output vertex the robot is driving up to,
including a 91 deg corner (the guard drops points that turn > 90 deg, but it only ever sees the raw path).
"""
import math

import numpy as np
import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.planning.judge import JudgePlanner  # noqa: E402
from line_follower.planning.shape import shape_path  # noqa: E402

CFG = dict(straight=True, vertex=True, eps=0.006, min_len=0.12, tol=0.008, tol_mean=0.004, jog=0.0,
           head=0.02, vtol=math.radians(20.0), vgap=0.16, vreach=0.12, step=0.02)


def corner(theta_deg, leg1=0.4, leg2=0.4, t=0.06, step=0.02, noise=0.0, seed=0):
    """Leg along +x to (0, 0), then a turn of theta (left), quadratic rounding with tangent t."""
    th = math.radians(theta_deg)
    d2 = np.array([math.cos(th), math.sin(th)])
    pts = [np.array([x, 0.0]) for x in np.arange(-leg1, -t + 1e-9, step)]
    A, V, B = np.array([-t, 0.0]), np.zeros(2), t * d2
    for u in np.linspace(0, 1, 7)[1:-1]:
        pts.append((1 - u) ** 2 * A + 2 * u * (1 - u) * V + u * u * B)
    pts += [s * d2 for s in np.arange(t, leg2 + 1e-9, step)]
    P = np.array(pts)
    if noise:
        rng = np.random.default_rng(seed)
        P = P + rng.normal(0, noise, P.shape)
    return [tuple(map(float, q)) for q in P]


def test_noisy_straight_is_projected_on_one_line():
    rng = np.random.default_rng(1)
    P = [(x, 0.3 + float(rng.normal(0, 0.002))) for x in np.arange(0.0, 0.8, 0.02)]
    out, mem = shape_path(P, dict(CFG, vertex=False))
    assert len(out) == len(P) and mem is None
    Q = np.array(out)
    c = Q.mean(axis=0)
    _, _, vt = np.linalg.svd(Q - c)
    assert np.abs((Q - c) @ vt[1]).max() < 1e-9          # collinear
    assert np.abs(Q[:, 1] - 0.3).max() < 0.004            # still on the line


@pytest.mark.parametrize('r', [0.10, 0.12])
def test_loop_arc_is_left_as_traced(r):
    a = np.arange(0, 1.5 * math.pi, 0.02 / r)
    P = [(r * math.cos(t), r * math.sin(t)) for t in a]
    out, _ = shape_path(P, CFG)
    assert np.allclose(np.array(out), np.array(P))


@pytest.mark.parametrize('theta', [90.0, 91.0, 75.0, 105.0, -90.0, -91.0])
def test_corner_becomes_vertex(theta):
    P = corner(theta, noise=0.001)
    out, mem = shape_path(P, CFG)
    assert mem is not None and len(mem) == 1
    assert np.hypot(*mem[0]['V']) < 0.006                 # the true vertex (0, 0)
    Q = np.array(out)
    assert np.min(np.hypot(Q[:, 0], Q[:, 1])) < 0.006     # the path passes through it
    # no rounding left: every point lies on one of the two legs
    th = math.radians(theta)
    d2 = np.array([math.cos(th), math.sin(th)])
    lat1 = np.abs(Q[:, 1])
    lat2 = np.abs(Q @ np.array([-d2[1], d2[0]]))
    assert np.minimum(lat1, lat2).max() < 0.006


@pytest.mark.parametrize('theta', [60.0, 120.0, 135.0])
def test_other_angles_not_sharpened(theta):
    P = corner(theta)
    out, mem = shape_path(P, CFG)
    assert mem is None


def test_loop_corner_is_not_a_vertex():
    # straight in along +x, a 0.1 m loop turning left 270 deg, then straight out along -y... (a turn of
    # -90 deg net): the legs meet at 90 deg but the bend is a loop, not a corner
    P = [(x, 0.0) for x in np.arange(-0.4, 0.0, 0.02)]
    r = 0.1
    for t in np.arange(0, 1.5 * math.pi, 0.02 / r):
        P.append((r * math.sin(t), r - r * math.cos(t)))
    P += [(-r + 0.0, r - s) for s in np.arange(0.0, 0.4, 0.02)]
    out, mem = shape_path(P, CFG)
    assert mem is None


# ---- planner level ------------------------------------------------------------------------
class Node(Frames):
    def __init__(self):
        self.map = LineMap()
        self.pose = (0.0, 0.0, 0.0)
        self.travel = 0.0
        self.path, self.path_end, self.t_point = [], 'open', None
        self.restorer = None
        self.controller = None
        self.last_observation = None
        self.params = {'restore_replace': False, 'relink_radius': 0.0, 'restore_mode': 'path',
                       'finish_min_dist': 10.0}

    def has_parameter(self, name):
        return False

    def get_parameter(self, name):
        class P:
            pass
        p = P()
        p.value = self.params[name]
        return p

    def get_logger(self):
        class L:
            def info(self, *a, **k):
                pass
            warning = error = info
        return L()


def draw(m, x0, y0, x1, y1, w=0.02):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / (RES / 2)) + 1
    r = int(w / 2 / RES)
    for t in np.linspace(0, 1, n):
        i, j = int(round((y0 + t * (y1 - y0)) / RES)) + C0, int(round((x0 + t * (x1 - x0)) / RES)) + C0
        m.grid[i - r:i + r + 1, j - r:j + r + 1] = 255


def l_map(theta_deg):
    m = LineMap()
    th = math.radians(theta_deg)
    draw(m, -0.2, 0.0, 0.6, 0.0)
    draw(m, 0.6, 0.0, 0.6 + 0.5 * math.cos(th), 0.5 * math.sin(th))
    return m


def drive(flags, theta, x_end=0.595):
    node = Node()
    node.map = l_map(theta)
    pl = JudgePlanner(node, flags)
    rec = []
    for x in np.arange(0.0, x_end, 0.01):
        node.pose = (float(x), 0.0, 0.0)
        node.travel = float(x)
        pl.replan()
        raw = pl._sh_raw if pl._sh_raw is not None else node.path
        rec.append((float(x), list(raw), list(node.path), node.path_end, node.t_point, pl))
    return rec


@pytest.mark.parametrize('theta', [90.0, 91.0])
def test_decisions_identical_with_shaping(theta):
    base = drive('right,freeze', theta)
    shp = drive('right,freeze,straight,vertex', theta)
    for (x, rb, ob, eb, tb, _), (_, rs, os_, es, ts, _) in zip(base, shp):
        assert rb == rs and eb == es and tb == ts, x


@pytest.mark.parametrize('theta', [90.0, 91.0, 100.0, -101.0])
def test_fk_kink_guard_keeps_the_output_vertex_near_the_robot(theta):
    rec = drive('right,freeze,straight,vertex', theta)
    V = np.array([0.6, 0.0])
    near = [r for r in rec if 0.6 - 0.12 <= r[0] <= 0.6 - 0.01]
    assert near
    for x, raw, out, _, _, pl in near:
        Q = np.array(out)
        # the output still passes through the vertex the robot is driving up to (within 12 cm)
        assert np.min(np.hypot(*(Q - V).T)) < 0.006, x


@pytest.mark.parametrize('theta,vtx', [(90.0, True), (91.0, True), (-89.0, True), (101.0, True), (-79.0, True),
                                       (75.0, False), (105.0, False), (-120.0, False)])
def test_default_corner_tolerance_is_90_pm_12(theta, vtx):
    """The planner defaults (SHAPE_VTOL 12 deg, trim 3 mm): a vertex for 90 +- 12 deg corners only."""
    pl = JudgePlanner(Node(), 'right,freeze,straight,vertex')
    assert pl.SHAPE_VTOL == 12.0
    cfg = dict(CFG, vtol=math.radians(pl.SHAPE_VTOL), trim=pl.SHAPE_TRIM)
    out, mem = shape_path(corner(theta, noise=0.001), cfg)
    assert (mem is not None) == vtx


@pytest.mark.parametrize('theta,cut', [(89.0, False), (90.0, False), (91.0, True), (100.0, True)])
def test_kink_guard_would_cut_a_vertex_over_90_so_it_only_sees_the_raw_path(theta, cut):
    """Why the order matters: _clean_leading_kink drops a point whose turn exceeds 90 deg in the first
    0.12 m. A 91 deg vertex handed to it would be cut (chord 1.4 cm inside); shaping runs after it, on
    the output only, and the raw path is restored before the next replan."""
    node = Node()
    pl = JudgePlanner(node, 'right,freeze,straight,vertex')
    th = math.radians(theta)
    d2 = np.array([math.cos(th), math.sin(th)])
    path = [(-0.04, 0.0), (-0.02, 0.0), (0.0, 0.0)] + [tuple(map(float, s * d2)) for s in (0.02, 0.04, 0.06, 0.08)]
    cleaned = pl._clean_leading_kink(path)
    assert ((0.0, 0.0) not in cleaned) == cut


@pytest.mark.parametrize('theta', [90.0, 91.0, 110.0])
def test_control_prune_keeps_a_vertex_ahead(theta):
    node = Node()
    pl = JudgePlanner(node, 'right,freeze')            # control_node's planner: prune only
    th = math.radians(theta)
    d2 = np.array([math.cos(th), math.sin(th)])
    node.path = [(-0.04, 0.0), (-0.02, 0.0), (0.0, 0.0)] + [tuple(map(float, s * d2)) for s in (0.02, 0.04, 0.06, 0.08)]
    node.pose = (-0.035, 0.0, 0.0)
    pl.prune()
    assert (0.0, 0.0) in node.path


@pytest.mark.parametrize('theta', [90.0, 91.0, -89.0, 105.0])
def test_vertex_output_contract(theta):
    """Contract with control (lead 12-06): V is one exact point, the points before / after it are on one
    straight line through V each, no duplicate points and no piece shorter than 1 cm."""
    P = corner(theta, noise=0.0015, seed=3)
    out, mem = shape_path(P, CFG)
    assert mem is not None and len(mem) == 1
    mem = mem[0]
    Q = np.array(out)
    V = np.asarray(mem['V'])
    iv = [k for k, q in enumerate(out) if np.hypot(*(np.asarray(q) - V)) < 1e-12]
    assert len(iv) == 1
    k = iv[0]
    seg = np.hypot(*np.diff(Q, axis=0).T)
    assert seg.min() >= 0.01 - 1e-12
    for part, d in ((Q[:k], mem['d1']), (Q[k + 1:], mem['d2'])):
        lat = (part - V) @ np.array([-d[1], d[0]])
        assert np.abs(lat).max() < 1e-9


# ---- straight gap link ('judge:gaplink', default off) ---------------------------------------
def gap_map(gap=0.12, resume_angle=0.0, lat=0.0, side_arm=False):
    """A line along +x to x=0.5 (seen), a seen-empty gap, the line resumes at x=0.5+gap."""
    m = LineMap()
    draw(m, -0.3, 0.0, 0.5, 0.0)
    a = math.radians(resume_angle)
    x0 = 0.5 + gap
    draw(m, x0, lat, x0 + 0.5 * math.cos(a), lat + 0.5 * math.sin(a))
    if side_arm:
        draw(m, 0.56, 0.0, 0.56, 0.4)                     # a branch leaving inside the gap (junction)
        m.grid[C0 - 3:C0 + 4, int(round(0.51 / RES)) + C0:int(round(0.555 / RES)) + C0] = 0
        m.grid[C0 - 3:C0 + 4, int(round(0.565 / RES)) + C0:int(round(x0 / RES)) + C0 - 1] = 0
    m.seen[:, :] = 1                                      # all looked at: the gap is seen empty
    return m


def plan_once(flags, m, x=0.30):
    node = Node()
    node.map = m
    node.pose = (x, 0.0, 0.0)
    node.travel = x
    pl = JudgePlanner(node, flags)
    pl.replan()
    raw = pl._sh_raw if pl._sh_raw is not None else node.path
    return node, pl, np.asarray(raw)


def test_gaplink_joins_a_collinear_paint_gap():
    m = gap_map(0.12)
    _, _, base = plan_once('right,freeze', m)
    assert base[:, 0].max() < 0.52                         # base stops at the gap
    node, pl, raw = plan_once('right,freeze,gaplink', gap_map(0.12))
    assert pl.n_gaplink == 1
    assert raw[:, 0].max() > 0.9                           # runs on along the resumed line
    assert np.abs(raw[:, 1]).max() < 0.01
    seg = np.hypot(*np.diff(raw, axis=0).T)
    assert seg.max() < 0.03


@pytest.mark.parametrize('kw', [dict(gap=0.20), dict(resume_angle=45.0), dict(resume_angle=-20.0),
                                dict(lat=0.04), dict(side_arm=True)])
def test_gaplink_refuses(kw):
    """Too long a gap, a line resuming at an angle (C2 mechanism B: a corner stub joined to the other
    leg at ~45 deg), offset sideways, or a branch at the gap (a junction, T3)."""
    node, pl, raw = plan_once('right,freeze,gaplink', gap_map(**kw))
    assert pl.n_gaplink == 0


def test_gaplink_only_on_a_short_path():
    """The join is for the short-path stall: with 0.5 m of path still ahead it waits (closed-loop sim: a far
    join traced on through the far map and took the wrong branch at the crossing)."""
    _, pl, raw = plan_once('right,freeze,gaplink', gap_map(0.12), x=0.0)
    assert pl.n_gaplink == 0 and raw[:, 0].max() < 0.52
    _, pl, raw = plan_once('right,freeze,gaplink', gap_map(0.12), x=0.20)
    assert pl.n_gaplink == 1 and raw[:, 0].max() > 0.9


def test_gaplink_off_by_default_and_no_change_without_gap():
    m = LineMap()
    draw(m, -0.3, 0.0, 1.5, 0.0)
    m.seen[:, :] = 1
    _, _, a = plan_once('right,freeze', m)
    _, pl, b = plan_once('right,freeze,gaplink', m)
    assert pl.n_gaplink == 0 and np.array_equal(a, b)
    assert JudgePlanner(Node(), 'right,freeze').GAP_LINK is False


# ---- 03:xx: run-end trim, vertex memory per corner, memory head guard ------------------------
def test_trim_leaves_no_step_where_a_straight_meets_a_curve():
    """A straight that runs into an arc: projecting the whole run moved its last point up to tol off the
    raw path next to an unmoved arc point (a kink control reads as kappa ~3 1/m). Trimmed, the output never
    turns more than the raw path does at the junction (+2 deg)."""
    rng = np.random.default_rng(5)
    P = [(x, 0.0) for x in np.arange(-0.4, 0.0, 0.02)]
    r = 0.15
    P += [(r * math.sin(t), r - r * math.cos(t)) for t in np.arange(0.02 / r, 0.5 * math.pi, 0.02 / r)]
    P = [(x, y + float(rng.normal(0, 0.0015))) for x, y in P]
    cfg = dict(CFG, vertex=False, trim=0.003)
    out, _ = shape_path(P, cfg)

    def turns(Q):
        Q = np.asarray(Q)
        a, b = Q[1:-1] - Q[:-2], Q[2:] - Q[1:-1]
        return np.degrees(np.abs(np.arctan2(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0], (a * b).sum(axis=1))))
    assert turns(out).max() <= turns(P).max() + 2.0


def two_corners(leg1):
    """+x leg of length leg1 into V1=(0,0), left turn, 0.3 m up to V2=(0,0.3), left turn, 0.3 m along -x;
    corners rounded (quadratic, tangent 6 cm) like the traced path."""
    def bend(A, V, B):
        return [tuple((1 - u) ** 2 * A + 2 * u * (1 - u) * V + u * u * B) for u in np.linspace(0, 1, 7)[1:-1]]
    t = 0.06
    P = [(x, 0.0) for x in np.arange(-leg1, -t + 1e-9, 0.02)]
    P += bend(np.array([-t, 0.0]), np.zeros(2), np.array([0.0, t]))
    P += [(0.0, y) for y in np.arange(t, 0.3 - t + 1e-9, 0.02)]
    P += bend(np.array([0.0, 0.3 - t]), np.array([0.0, 0.3]), np.array([-t, 0.3]))
    P += [(-x, 0.3) for x in np.arange(t, 0.3 + 1e-9, 0.02)]
    return [tuple(map(float, q)) for q in P]


def test_near_corner_kept_while_the_next_corner_is_seen():
    """Robot 9 cm before V1: leg 1 is too short to fit, V2 is detected. The memory of V1 is kept and drawn
    (before 03:xx one memory slot was overwritten by V2 and V1 dropped out of the output)."""
    cfg = dict(CFG, vtol=math.radians(12.0), trim=0.003)
    _, mem = shape_path(two_corners(0.40), cfg, pose=(-0.40, 0.0, 0.0))
    assert mem is not None and any(np.hypot(*m['V']) < 0.006 for m in mem)
    out, mem2 = shape_path(two_corners(0.09), cfg, pose=(-0.09, 0.0, 0.0), mem=mem)
    Q = np.array(out)
    assert np.min(np.hypot(*Q.T)) < 0.006                                   # V1 drawn
    assert np.min(np.hypot(Q[:, 0], Q[:, 1] - 0.3)) < 0.006                 # V2 drawn
    assert any(np.hypot(*m['V']) < 0.006 for m in mem2)


def test_memory_not_drawn_when_the_raw_path_left_the_leg():
    """The remembered first leg no longer matches the raw path 10+ cm before the vertex (V3_06 108 s, C11:
    projecting the head onto the old leg moved the output 15 cm off the raw path): no vertex drawn."""
    cfg = dict(CFG, vtol=math.radians(12.0), trim=0.003)
    mem = [dict(V=np.zeros(2), d1=np.array([1.0, 0.0]), d2=np.array([0.0, 1.0]), w=0.5)]
    P = two_corners(0.30)
    P = [(x, y + (0.04 if x < -0.12 else 0.0)) for x, y in P]             # head 4 cm off the old leg
    out, _ = shape_path(P[:8] + P[8:], cfg, pose=(-0.30, 0.04, 0.0), mem=mem)
    Q, R0 = np.array(out), np.array(P)
    lead = Q[(Q[:, 0] < -0.12) & (Q[:, 1] < 0.2)]
    assert np.abs(lead[:, 1] - 0.04).max() < 0.005                        # head stays where it was traced
