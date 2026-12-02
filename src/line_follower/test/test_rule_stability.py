"""Stability gate of the Python RuleController (same rule as the C++ tracker, spec 7)."""
import math
from types import SimpleNamespace

import pytest

from line_follower.control.rule import RuleController

DT = 0.02
BASE = dict(v_max=0.26, v_min=0.06, a_lat=0.25, a_dec=0.3, a_acc=0.6, omega_max=3.0,
            speed_profile=[0.0], v_hill=0.25, lookahead_min=0.10, lookahead_gain=0.30,
            pid_kp=0.0, pid_ki=0.0, pid_kd=0.0, sharp_turn_v=0.0,
            stab_gate=False, stab_a_ref=0.25, stab_alpha_ref_deg=20.0, stab_lo=0.5, stab_hi=1.0,
            stab_tau_low=0.2, stab_tau_high=1.0, stab_dec=0.3, stab_heading_v_ref=0.2,
            stab_v_free=0.10)


def make(v0=0.2, w0=0.0, **over):
    params = dict(BASE, **over)
    node = SimpleNamespace(travel=1.0, pitch_f=0.0, t_point=None, path_end='len', v_cmd=v0, w_cmd=w0,
                           get_parameter=lambda k: SimpleNamespace(value=params[k]))
    return RuleController(node), node


def step(c, rp):
    v, w = c.compute(rp, DT)
    c.node.v_cmd, c.node.w_cmd = v, w
    return v, w


def straight():
    return [(0.02 * k, 0.0) for k in range(1, 60)]


def curve():
    return [(0.02 * k, 0.03 + 0.001 * k * k) for k in range(1, 40)]


def sharp():
    return [(0.0, 0.3 + 0.02 * k) for k in range(1, 20)]


def target25(d=1.0):
    """Straight path whose first point beyond any lookahead sits at 25 deg."""
    a = math.radians(25)
    return [(d * math.cos(a), d * math.sin(a))]


def run(c, rp, n):
    return [step(c, rp) for _ in range(n)]



def _offset():
    return [(0.02 * k, 0.08) for k in range(1, 50)]


# (rp, param overrides, v0) driven for 12 closed-loop ticks; expected (v, w) are the outputs of
# rule.py at commit 543f58c (before the stability gate existed), frozen as literals.
SCENARIOS = {
    'straight': (straight, {}, 0.1),
    'curve': (curve, {}, 0.2),
    'offset': (_offset, {}, 0.15),
    'sharp': (sharp, {}, 0.2),
    'profile': (straight, {'speed_profile': [0.0, 5.0, 0.15, 5.0, 9.0, 0.2]}, 0.1),
    'pid': (curve, {'pid_kp': 3.0, 'pid_ki': 1.0, 'pid_kd': 0.2}, 0.2),
}
FROZEN = {'curve': [(0.21200000000000002, 1.1573934254849576),
           (0.22400000000000003, 1.2229062608897665),
           (0.23600000000000004, 1.2884190962945756),
           (0.24800000000000005, 1.3539319316993847),
           (0.2576583632367066, 1.4066608284499025),
           (0.2576583632367066, 1.4066608284499025),
           (0.2576583632367066, 1.4066608284499025),
           (0.2576583632367066, 1.4066608284499025),
           (0.2576583632367066, 1.4066608284499025),
           (0.2576583632367066, 1.4066608284499025),
           (0.2576583632367066, 1.4066608284499025),
           (0.2576583632367066, 1.4066608284499025)],
 'offset': [(0.162, 0.9969230769230769),
            (0.17400000000000002, 1.070769230769231),
            (0.18600000000000003, 1.1446153846153848),
            (0.19800000000000004, 1.2184615384615387),
            (0.21000000000000005, 1.0500000000000003),
            (0.22200000000000006, 1.1100000000000003),
            (0.23400000000000007, 1.1700000000000004),
            (0.24600000000000008, 1.2300000000000004),
            (0.25800000000000006, 1.2900000000000003),
            (0.26, 1.3),
            (0.26, 1.3),
            (0.26, 1.3)],
 'pid': [(0.21200000000000002, 1.2510134254849576),
         (0.22400000000000003, 1.3171462608897666),
         (0.23600000000000004, 1.3832790962945756),
         (0.24800000000000005, 1.4494119316993848),
         (0.2576583632367066, 1.5027608284499026),
         (0.2576583632367066, 1.5033808284499024),
         (0.2576583632367066, 1.5040008284499025),
         (0.2576583632367066, 1.5046208284499025),
         (0.2576583632367066, 1.5052408284499026),
         (0.2576583632367066, 1.5058608284499024),
         (0.2576583632367066, 1.5064808284499025),
         (0.2576583632367066, 1.5071008284499026)],
 'profile': [(0.112, 0.0),
             (0.124, 0.0),
             (0.136, 0.0),
             (0.14800000000000002, 0.0),
             (0.15, 0.0),
             (0.15, 0.0),
             (0.15, 0.0),
             (0.15, 0.0),
             (0.15, 0.0),
             (0.15, 0.0),
             (0.15, 0.0),
             (0.15, 0.0)],
 'sharp': [(0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0),
           (0.0, 3.0)],
 'straight': [(0.112, 0.0),
              (0.124, 0.0),
              (0.136, 0.0),
              (0.14800000000000002, 0.0),
              (0.16000000000000003, 0.0),
              (0.17200000000000004, 0.0),
              (0.18400000000000005, 0.0),
              (0.19600000000000006, 0.0),
              (0.20800000000000007, 0.0),
              (0.22000000000000008, 0.0),
              (0.2320000000000001, 0.0),
              (0.2440000000000001, 0.0)]}


@pytest.mark.parametrize('name', sorted(SCENARIOS))
def test_gate_off_matches_pre_gate_rule(name):
    mk, over, v0 = SCENARIOS[name]
    c, _ = make(v0=v0, **over)
    assert run(c, mk(), 12) == FROZEN[name]


def test_exposes_stability_and_state_and_reset():
    c, _ = make(v0=0.2)
    step(c, target25())
    assert c.stability > 0.0 and c.stab_state in ('stable', 'settling', 'unstable')
    c.reset()
    assert c.stability == 0.0


def test_settling_blocks_acceleration():
    # curve term v*|w|/a_ref = 0.15*1.25/0.25 = 0.75 -> SETTLING
    v0, w0 = 0.15, 1.25
    off, _ = make(v0=v0, w0=w0)
    on, _ = make(v0=v0, w0=w0, stab_gate=True)
    v_off, _ = off.compute(straight(), DT)
    v_on, _ = on.compute(straight(), DT)
    assert 0.5 <= on.stability < 1.0 and on.stab_state == 'settling'
    assert v_off > v0 + 1e-9
    assert v_on == pytest.approx(v0)


def test_unstable_decelerates_down_to_free_speed():
    c, _ = make(v0=0.2, w0=3.0, stab_gate=True)      # S = 0.2*3/0.25 = 2.4; 1.2 even at v_free
    vs = []
    for i in range(40):
        c.node.w_cmd = 3.0                           # keep the curve term high
        vs.append(step(c, straight())[0])
        if i < 2:
            assert c.stab_state == 'unstable'
    assert vs[0] == pytest.approx(0.2 - 0.3 * DT)
    assert vs[1] == pytest.approx(0.2 - 2 * 0.3 * DT)
    assert vs[-1] == pytest.approx(0.10)            # stops at stab_v_free
    assert min(vs) >= 0.10 - 1e-9


def test_free_band_allows_acceleration_below_v_free():
    c, _ = make(v0=0.05, w0=3.0, stab_gate=True)    # S = 0.6 -> settling
    v, _ = c.compute(straight(), DT)
    assert c.stab_state == 'settling'
    assert v == pytest.approx(0.05 + 0.6 * DT)
    c2, _ = make(v0=0.095, w0=3.0, stab_gate=True)
    v2, _ = c2.compute(straight(), DT)
    assert v2 == pytest.approx(0.10)


def test_heading_term_scales_with_speed():
    s = {}
    for v0 in (0.05, 0.1, 0.2, 0.26):
        c, _ = make(v0=v0)
        c.compute(target25(), DT)
        s[v0] = c.stability
    k = 25.0 / 20.0
    assert s[0.05] == pytest.approx(k * 0.05 / 0.2, rel=1e-3)
    assert s[0.1] == pytest.approx(k * 0.1 / 0.2, rel=1e-3)
    assert s[0.2] >= 1.25 - 1e-6 and s[0.26] >= 1.25 - 1e-6


@pytest.mark.parametrize('v_hold', [0.06, 0.26])
def test_release_time_depends_on_speed(v_hold):
    s0 = 1.5
    c, node = make(v0=v_hold, stab_gate=False)
    c.stability = s0
    tau = 0.2 + (1.0 - 0.2) * min(1.0, v_hold / 0.26)
    expect = math.ceil(tau * math.log(s0 / 0.5) / DT)
    n = 0
    while c.stability >= 0.5 and n < 2000:
        node.v_cmd, node.w_cmd = v_hold, 0.0
        c.compute(straight(), DT)
        n += 1
    assert abs(n - expect) <= 1
