"""Control phase 5 (control team): noise-robust speed law and 90-degree vertex turns. All off by default.

speed_law 'seg' (default 'curv' = rule.py's 6 cm chord law, unchanged)
    rule.py takes kappa = |dh| / seg over >= 5 cm chords (6 cm on the 2 cm path): a lateral path wobble
    sigma reads as kappa_sd ~ sqrt(6) sigma / seg^2 ~ 680 sigma, so 1-2 mm already gives kappa ~1 1/m and
    v_c = sqrt(a_lat / kappa) ~ 0.22 m/s. Real bags 12-05 (control/TRACK.md 2, sim/noise_speed.py): on
    straights with no corner in braking reach the curvature limit was below v_max - 0.03 in 37-44 % of the
    paths at v_max 0.25 (V3_06 / V3_08), bound by the first chords (s ~0.07 m), corr(v_lim, /cmd_vel v)
    0.87-0.90; the same paths replaced by their least-squares line: 0 %.
    'seg': the path is resampled every 1 cm and the heading change is taken between chords of
    speed_chord (0.12 m) -> 4x less noise for the same sigma; a junction at the robot uses the robot
    heading as the back chord (a corner closer than one chord still counts). kappa below speed_kdead
    reads as straight (R > 1/kdead). A lower limit is applied only after it has held speed_hold_s (a
    max filter over time: one-frame kinks do not brake; a real corner holds its limit and is seen
    0.6-1.1 m ahead, braking needs ~0.2 m). Corners: a 90 deg vertex gives kappa ~ (pi/2) / 0.12 = 13 1/m
    -> v_c = v_min as before; braking distance counted from half a chord before the junction.

vertex_turn 'off' | 'pivot' | 'arc' | 'short' (default 'off' = plain pure pursuit, which cuts the corner)
    A vertex = a heading change >= vertex_min_deg between vertex_chord chords of the path (planning's
    judge:...,vertex draws it as an exact point between two straight legs; a raw rounded corner works
    too: V = the intersection of the two legs). It is remembered in the odom frame while the robot
    drives up to it (the camera loses it 0.35 m before), updated by every new sighting within 8 cm.
    'pivot'  approach on the incoming line (target on that line, not on the outgoing leg), brake to a
             stop with the axle vertex_stop_off past V, turn on the spot to the outgoing heading, go on.
             The body centre (6.45 cm behind the axle) then passes over V on the outgoing leg.
    'arc'    approach on the incoming line at most v = wheel_cap / (1 + 0.1435 / R), start an arc of
             radius vertex_radius R * tan(turn / 2) before V, end it at the outgoing heading. Axle passes
             0.414 R inside V, body centre ~1 cm outside (R 0.05).
    'short'  plain pure pursuit on the path with lookahead vertex_lookahead and speed vertex_v from
             0.3 m before V until it is passed.
    Runtime inputs only (R1): the path and the odometry pose.
"""
import math

import numpy as np

L_HALF = 0.1435          # half track [m]


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def resample(rp, step=0.01):
    """rp (robot frame, nearest first) -> points every `step` along the polyline (first point kept)."""
    p = np.asarray(rp, np.float64)
    if len(p) < 2:
        return p
    d = np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1]))
    s = np.r_[0.0, np.cumsum(d)]
    if s[-1] < step:
        return p
    q = np.arange(0.0, s[-1] + 1e-9, step)
    return np.c_[np.interp(q, s, p[:, 0]), np.interp(q, s, p[:, 1])]


def curve_kappa(rp, span=0.03, offsets=(0.0, 0.06, 0.12), step=0.01):
    """Sustained curvature of the path just ahead [1/m]: the smallest Menger curvature of the point
    triples (o, o + span, o + 2 span) for o in offsets, three 6 cm pieces one after the other over the
    first 0.18 m. An arc (the r 0.09 m teardrop loop: 11 1/m) reads its curvature on every piece; a
    vertex lies inside one piece at most, the straight ones read ~0, so it does not count. 0 if too short."""
    P = resample(rp, step)
    m = int(round(span / step))
    k_min = None
    for o in offsets:
        i = int(round(o / step))
        if i + 2 * m >= len(P):
            return 0.0
        a, b, c = P[i], P[i + m], P[i + 2 * m]
        ab, bc, ca = math.hypot(*(b - a)), math.hypot(*(c - b)), math.hypot(*(a - c))
        cross = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        k = 2.0 * cross / max(ab * bc * ca, 1e-12)
        k_min = k if k_min is None else min(k_min, k)
    return float(k_min or 0.0)


def seg_vlim(rp, v_max, v_min, a_lat, a_dec, chord=0.12, kdead=0.6, step=0.01):
    """Long-chord curvature speed limit (see module doc). Returns (v_lim, s_bind, kappa_bind)."""
    P = resample(rp, step)
    n = len(P)
    if n < 2:
        return v_max, None, None
    m = max(2, int(round(chord / step)))
    s0 = math.hypot(P[0, 0], P[0, 1])
    v_lim, s_b, k_b = v_max, None, None
    # junction at the robot: back chord = the robot heading (0 in the robot frame)
    j = min(m, n - 1)
    L0 = j * step
    if L0 >= 0.04:
        h = math.atan2(P[j, 1] - P[0, 1], P[j, 0] - P[0, 0])
        k = abs(h) / max(L0, 1e-3) - kdead
        if k > 0:
            vc = max(v_min, min(v_max, math.sqrt(a_lat / k)))
            if vc < v_lim:
                v_lim, s_b, k_b = vc, s0, k + kdead
    for i in range(m, n - m, 2):
        h1 = math.atan2(P[i, 1] - P[i - m, 1], P[i, 0] - P[i - m, 0])
        h2 = math.atan2(P[i + m, 1] - P[i, 1], P[i + m, 0] - P[i, 0])
        k = abs(wrap(h2 - h1)) / (m * step) - kdead
        if k <= 0:
            continue
        vc = max(v_min, min(v_max, math.sqrt(a_lat / k)))
        s = s0 + i * step
        v = math.sqrt(vc * vc + 2.0 * a_dec * max(0.0, s - 0.5 * m * step - 0.10))
        if v < v_lim:
            v_lim, s_b, k_b = v, s, k + kdead
    return v_lim, s_b, k_b


class HoldFilter:
    """Max of the values of the last `hold` seconds: a lower value is applied only after it has held."""

    def __init__(self):
        self.buf = []              # (t, v)

    def __call__(self, t, v, hold):
        if hold <= 0.0:
            self.buf = []
            return v
        self.buf.append((t, v))
        while self.buf and self.buf[0][0] < t - hold:
            self.buf.pop(0)
        return max(q[1] for q in self.buf)

    def reset(self):
        self.buf = []


def find_vertex(rp, chord=0.08, min_deg=60.0, max_dist=0.8, step=0.01, leg_tol=0.012, leg_min=0.15, max_deg=120.0):
    """First vertex of the path ahead: (V (robot frame), h_in, h_out, turn angle, arc distance) or None.
    Both legs must be straight (max residual <= leg_tol about their line) and the outgoing one >= leg_min
    long: a 90 deg arc into the r 0.1 m loop is not a vertex (sim 02:4x: a pivot there lost the loop).
    The turn must be <= max_deg: a path folding back on itself (U-turn, e.g. inside the loop or at a leg
    end not seen yet) is not a corner to turn on (sim 03:0x: an arc turn of -179 deg lost the loop).
    leg_min 0.15 m: the finish T bar (0.10 m either side) is not an outgoing leg (sim 03:3x: an arc turn
    onto the bar 10 cm before it, the finish not yet accepted)."""
    P = resample(rp, step)
    n = len(P)
    m = max(2, int(round(chord / step)))
    if n < 2 * m + 1:
        return None
    s0 = math.hypot(P[0, 0], P[0, 1])
    thr = math.radians(min_deg)
    best = None
    for i in range(m, n - m):
        if s0 + i * step > max_dist + chord:
            break
        h1 = math.atan2(P[i, 1] - P[i - m, 1], P[i, 0] - P[i - m, 0])
        h2 = math.atan2(P[i + m, 1] - P[i, 1], P[i + m, 0] - P[i, 0])
        d = wrap(h2 - h1)
        if abs(d) >= thr:
            if best is None or abs(d) > abs(best[1]):
                best = (i, d)
        elif best is not None:
            break                  # past the first turn
    if best is None:
        return None
    i, _ = best
    # legs: incoming from up to 3 chords back to half a chord before i, outgoing likewise after i
    a0, a1 = max(0, i - 3 * m), max(1, i - m // 2)
    b0, b1 = min(n - 2, i + m // 2), min(n - 1, i + 3 * m)
    if (b1 - b0) * step < leg_min - m // 2 * step:
        return None
    hin = _leg_dir(P[a0:a1 + 1])
    hout = _leg_dir(P[b0:b1 + 1])
    if hin is None or hout is None:
        return None
    if _leg_res(P[a0:a1 + 1], hin) > leg_tol or _leg_res(P[b0:b1 + 1], hout) > leg_tol:
        return None
    turn = wrap(hout - hin)
    if abs(turn) < thr or abs(turn) > math.radians(max_deg):
        return None
    V = _intersect(P[a0:a1 + 1].mean(axis=0), hin, P[b0:b1 + 1].mean(axis=0), hout)
    if V is None or math.hypot(V[0] - P[i, 0], V[1] - P[i, 1]) > 0.06:
        V = P[i]
    return (float(V[0]), float(V[1])), hin, hout, turn, s0 + i * step


def _leg_dir(Q):
    if len(Q) < 2:
        return None
    d = Q[-1] - Q[0]
    if math.hypot(d[0], d[1]) < 0.015:
        return None
    c = Q.mean(axis=0)
    X = Q - c
    sxx, syy, sxy = float((X[:, 0] ** 2).sum()), float((X[:, 1] ** 2).sum()), float((X[:, 0] * X[:, 1]).sum())
    th = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    if math.cos(th) * d[0] + math.sin(th) * d[1] < 0.0:
        th += math.pi
    return wrap(th)


def _leg_res(Q, h):
    c = Q.mean(axis=0)
    return float(np.abs((Q[:, 0] - c[0]) * -math.sin(h) + (Q[:, 1] - c[1]) * math.cos(h)).max())


def _intersect(c1, h1, c2, h2):
    d1 = np.array([math.cos(h1), math.sin(h1)])
    d2 = np.array([math.cos(h2), math.sin(h2)])
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-6:
        return None
    w = np.asarray(c2) - np.asarray(c1)
    t = (w[0] * d2[1] - w[1] * d2[0]) / den
    return np.asarray(c1) + t * d1


class VertexTurn:
    """Vertex memory (odom frame) + approach / turn state machine (module doc)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.mem = None            # dict(V, hin, hout, turn, t_seen)
        self.state = 'idle'        # idle / approach / turn
        self.t_turn = None
        self.done = None           # (V, t) of the last vertex turned
        self.log = None

    # -- frames ------------------------------------------------------------------
    @staticmethod
    def to_odom(pose, p):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return (pose[0] + c * p[0] - s * p[1], pose[1] + s * p[0] + c * p[1])

    @staticmethod
    def to_robot(pose, p):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = p[0] - pose[0], p[1] - pose[1]
        return (c * dx + s * dy, -s * dx + c * dy)

    def observe(self, rp, pose, t, cfg):
        """New sighting from the path ahead (robot frame) -> memory."""
        if self.state == 'turn':
            return
        f = find_vertex(rp, cfg['chord'], cfg['min_deg'], cfg['detect_max'])
        if f is None:
            # not seen any more: forget it (also while approaching, unless it is already within one
            # chord of the axle, where the path can no longer show it: e.g. the planner chose the other
            # branch of a T after a few frames)
            if self.mem is not None and t - self.mem['t_seen'] > cfg['forget_s']:
                if self.state == 'idle' or self.geometry(pose)[2] > cfg['chord'] + 0.04:
                    self.mem, self.state = None, 'idle'
            return
        V, hin, hout, turn, dist = f
        Vo = self.to_odom(pose, V)
        if self.done is not None and math.hypot(Vo[0] - self.done[0][0], Vo[1] - self.done[0][1]) < 0.15 \
                and t - self.done[1] < 3.0:
            return                 # the vertex just turned (its outgoing leg still starts there)
        rec = dict(V=Vo, hin=wrap(pose[2] + hin), hout=wrap(pose[2] + hout), turn=turn, t_seen=t, dist=dist, n=1)
        m = self.mem
        if m is None:
            self.mem = rec
        elif math.hypot(Vo[0] - m['V'][0], Vo[1] - m['V'][1]) < 0.08 and turn * m['turn'] > 0:
            # nearer sightings are better: take the newest, count the sightings
            rec['n'] = m.get('n', 1) + 1
            self.mem = rec
        elif dist < m.get('dist', 9.0) - 0.05 and self.state == 'idle':
            self.mem = rec         # a nearer, different vertex

    def geometry(self, pose):
        m = self.mem
        Vr = self.to_robot(pose, m['V'])
        a = m['hin'] - pose[2]
        din = (math.cos(a), math.sin(a))
        d_along = Vr[0] * din[0] + Vr[1] * din[1]          # axle -> V along the incoming line
        lat = -Vr[0] * din[1] + Vr[1] * din[0]             # + = incoming line left of the axle
        return Vr, din, d_along, lat


def fold_cut(rp, chord=0.03, fold_deg=150.0, step=0.01):
    """Index into rp of the first point where the path turns back on itself (heading change > fold_deg
    between chords of `chord`), or None. A 90 deg corner or the r 0.09 m loop never folds."""
    p = np.asarray(rp, np.float64)
    if len(p) < 4:
        return None
    d = np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1]))
    s = np.r_[0.0, np.cumsum(d)]
    if s[-1] < 3 * chord:
        return None
    q = np.arange(0.0, s[-1] + 1e-9, step)
    P = np.c_[np.interp(q, s, p[:, 0]), np.interp(q, s, p[:, 1])]
    m = max(2, int(round(chord / step)))
    thr = math.radians(fold_deg)
    for i in range(m, len(P) - m):
        h1 = math.atan2(P[i, 1] - P[i - m, 1], P[i, 0] - P[i - m, 0])
        h2 = math.atan2(P[i + m, 1] - P[i, 1], P[i + m, 0] - P[i, 0])
        if abs(wrap(h2 - h1)) > thr:
            # back to the original points: the last one at or before this arc length
            return int(np.searchsorted(s, q[i], side='right') - 1)
    return None
