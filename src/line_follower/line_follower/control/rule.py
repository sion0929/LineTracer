"""Rule-based control: pure pursuit + curvature speed limit (original user algorithm).

Owner: rule-based teammate. Moved verbatim from FollowerNode.control(). Tune via the node
parameters (v_max, a_lat, lookahead_* ...).

2026-12-05 (real-robot bags man_03 .. man_08): the lookahead target is only taken from the path
AHEAD of the robot.
  * passed points: after a corner the path could still start 12-18 cm behind the axle (prune keeps
    them when the path's first segment runs sideways); the target was the first point >= lookahead
    away, i.e. that point behind, and the robot spun round on the spot. Now the points before the
    path point closest to the robot are skipped.
  * driven trail: the controller remembers where the robot drove (odom, last TRAIL_LEN m). A path
    whose leading points all lie on that trail leads back the way the robot came: it is refused
    (stand still REFUSE_HOLD s, then turn on the spot so the camera sweeps for the way on) and only
    taken after REFUSE_MAX s (a real dead end).
  * camera stalls: while no new /lf/path comes (camera stalled 1.5-9 s) the robot keeps following the
    remembered path with the live odometry pose, as before (logged). It stops only while the POSE is
    older than POSE_TIMEOUT s: man_08 58.7 s, pose frozen 2.8 s with the camera, the robot drove on at
    0.15 m/s on a frozen pose and overshot a corner. The split control_node stamps node.pose_rx /
    node.path_rx; without them (single node) these checks are off.
A path that simply ends at the robot is left to the node's search as before.

2026-12-06 (control phase 5, off by default): speed_law 'seg' (long-chord curvature, dead band, hold)
and vertex_turn 'pivot' / 'arc' / 'short' for 90-degree vertices, see control/segment.py; lookahead_kappa:
lookahead at most k / kappa in a sustained tight curve (the teardrop loop).
"""
import math

import numpy as np

from .base import Controller
from .segment import L_HALF, HoldFilter, VertexTurn, curve_kappa, resample, seg_vlim


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RuleController(Controller):
    TRAIL_STEP = 0.02      # m between remembered positions of the driven trail
    TRAIL_LEN = 3.0        # m of trail remembered (older ground may be driven again, e.g. a crossing)
    TRAIL_SKIP = 0.10      # m: the newest trail (under / just behind the axle) is not checked
    TRAIL_R = 0.05         # m: a path point this close to the trail counts as driven over
    # the closest path point is searched among the first NEAR_WINDOW points (~1 m: after a 5.8 s camera
    # stall the path still started 0.77 m back along the trail)
    NEAR_WINDOW = 50
    REFUSE_HOLD = 1.0      # s: path only leads back -> stand still first (planning may change it)
    REFUSE_TURN = 0.8      # rad/s: then turn on the spot (same rate as the node's search turn)
    REFUSE_MAX = 5.0       # s: then follow it after all (a real dead end); 0 = never refuse
    POSE_TIMEOUT = 0.5     # s without a new pose (node.pose_rx, split control_node): stop
    PATH_STALE = 0.5       # s without a new path: log that the remembered path is followed

    def __init__(self, node):
        super().__init__(node)
        self.trail = []            # (x, y) odom, oldest first; kept across reset()
        self.refuse_s = 0.0
        self.e_int, self.e_prev = 0.0, None
        self.t_acc = 0.0           # controller time (sum of dt)
        self.hold = HoldFilter()   # speed_law seg
        self.vt = VertexTurn()     # vertex_turn (memory kept across reset(): a search during a turn)

    def reset(self):
        self.e_int, self.e_prev = 0.0, None
        self.refuse_s = 0.0
        self._remember()           # the node's search creep is driven trail too

    # ---- path ahead -------------------------------------------------------------
    def _warn(self, msg):
        log = getattr(self.node, 'get_logger', None)
        if log is not None:
            log().warning(msg, throttle_duration_sec=1.0)

    def _age(self, attr):
        """Seconds since node.<attr> was stamped (split control_node), or None (unknown)."""
        rx = getattr(self.node, attr, None)
        clock = getattr(self.node, 'get_clock', None)
        if rx is None or clock is None:
            return None
        return clock().now().nanoseconds * 1e-9 - rx

    def _remember(self):
        pose = getattr(self.node, 'pose', None)
        if pose is None:
            return
        tr = self.trail
        if not tr or math.hypot(pose[0] - tr[-1][0], pose[1] - tr[-1][1]) >= self.TRAIL_STEP:
            tr.append((float(pose[0]), float(pose[1])))
            keep = int(round(self.TRAIL_LEN / self.TRAIL_STEP))
            if len(tr) > keep:
                del tr[:len(tr) - keep]

    def _ahead(self, rp):
        """(near, start): near = rp from the path point closest to the robot on (the points before
        it are passed); start = index in near of the first point not on the driven trail
        (len(near) when every point lies on it)."""
        win = min(len(rp), self.NEAR_WINDOW)
        k = min(range(win), key=lambda i: rp[i][0] * rp[i][0] + rp[i][1] * rp[i][1])
        near = rp[k:] if len(rp) - k >= 2 else rp[-2:]
        pose = getattr(self.node, 'pose', None)
        old = self.trail[:len(self.trail) - int(round(self.TRAIL_SKIP / self.TRAIL_STEP))]
        if pose is None or not old:
            return near, 0
        t = np.asarray(old, np.float64)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = t[:, 0] - pose[0], t[:, 1] - pose[1]
        tx, ty = c * dx + s * dy, -s * dx + c * dy             # trail in the robot frame
        p = np.asarray(near, np.float64)
        d2 = (p[:, 0:1] - tx[None, :]) ** 2 + (p[:, 1:2] - ty[None, :]) ** 2
        on = d2.min(axis=1) < self.TRAIL_R * self.TRAIL_R
        off = np.nonzero(~on)[0]
        return near, int(off[0]) if len(off) else len(near)

    def compute(self, rp, dt):
        self.t_acc += dt
        if self._gp('vertex_turn', 'off') != 'off':
            cmd = self._vertex_pre(rp)
            if cmd is not None:
                return cmd
        age = self._age('pose_rx')
        if age is not None and age > self.POSE_TIMEOUT:
            self._warn(f'control: no new pose for {age:.1f} s: stopped')
            return 0.0, 0.0
        age = self._age('path_rx')
        if age is not None and age > self.PATH_STALE:
            self._warn(f'control: no new path for {age:.1f} s (camera stalled?): following the remembered path')
        self._remember()
        near, start = self._ahead(rp)
        if len(near) - start < 2:
            # every point ahead lies on the trail just driven: the path leads back
            self.refuse_s += dt
            if self.REFUSE_MAX > 0.0 and self.refuse_s < self.REFUSE_MAX:
                if self.refuse_s < self.REFUSE_HOLD:
                    self._warn('control: path leads back over the driven trail: holding')
                    return 0.0, 0.0
                self._warn('control: path leads back over the driven trail: turning to search')
                return 0.0, self.REFUSE_TURN * getattr(self.node, 'last_turn', 1.0)
            self._warn(f'control: path led back for {self.refuse_s:.1f} s: following it (dead end)')
            start = 0
        else:
            self.refuse_s = 0.0
        return self.track(near, start, dt)

    def track(self, rp, start, dt):
        """Pure pursuit on rp (robot frame, nearest first); the target is taken from rp[start:]."""
        node = self.node
        gp = node.get_parameter
        v_max, v_min = gp('v_max').value, gp('v_min').value
        a_lat, a_dec, a_acc = gp('a_lat').value, gp('a_dec').value, gp('a_acc').value
        w_max = gp('omega_max').value

        # top speed here: v_max, or the track-specific plan [s_from, s_to, v, ...]
        # (s = distance driven), braking early for slower windows ahead
        v_top, v_brake = v_max, 1e9
        prof = list(gp('speed_profile').value)
        for k in range(0, len(prof) - 2, 3):
            s0, s1, vw = prof[k], prof[k + 1], prof[k + 2]
            if s0 <= node.travel < s1:
                v_top = vw
            elif s0 > node.travel:
                v_brake = min(v_brake, math.sqrt(vw * vw + 2.0 * a_dec * (s0 - node.travel)))
        v_max = min(v_top, v_brake) if v_top > v_brake else v_top
        v_max = max(v_max, v_min)

        # speed limit from the curvature of the path ahead, with braking distance
        v_lim = v_max
        s, a, prev_h = math.hypot(*rp[0]), rp[0], None
        law = self._gp('speed_law', 'curv')
        # vertex_turn: the remembered vertex is the vertex controller's (its own approach speed); the
        # curvature law looks only at the path up to it
        cut = self._vertex_cut(rp) if self._gp('vertex_turn', 'off') != 'off' else None
        rp_c = rp if cut is None else rp[:cut + 1]
        s_full = s + sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(rp[:-1], rp[1:]))
        if law == 'seg':
            v_c, _, _ = seg_vlim(rp_c, v_max, v_min, a_lat, a_dec, gp('speed_chord').value, gp('speed_kdead').value)
            v_lim = self.hold(self.t_acc, v_c, gp('speed_hold_s').value)
            rp_k = []
        else:
            rp_k = rp_c[1:]
        for b in rp_k:
            seg = math.hypot(b[0] - a[0], b[1] - a[1])
            if seg < 0.05:
                continue
            h = math.atan2(b[1] - a[1], b[0] - a[0])
            if prev_h is not None:
                kappa = abs(wrap(h - prev_h)) / seg
                v_c = max(v_min, min(v_max, math.sqrt(a_lat / max(kappa, 1e-3))))
                v_lim = min(v_lim, math.sqrt(v_c * v_c + 2.0 * a_dec * max(0.0, s - 0.10)))
            prev_h, a = h, b
            s += seg
        if law == 'seg' or cut is not None:
            s = s_full             # the plain path length for the open-end limit below
        if abs(node.pitch_f) > math.radians(3.0):
            v_lim = min(v_lim, gp('v_hill').value)
        # do not outrun what has been seen (unless the path ends at the finish T)
        if node.t_point is not None:
            d = math.hypot(*node.to_robot(*node.t_point))
            v_lim = min(v_lim, math.sqrt(2.0 * a_dec * max(0.0, d - 0.01)) + 0.04)
        elif node.path_end in ('open', 't'):
            # 't' here = a T the planner did not accept as the finish (e.g. judge.t_min_travel): the
            # path still ends there. V2_01 2nd corner: a 9 cm 't' path got no limit, v 0.25 at w -3
            v_lim = min(v_lim, math.sqrt(v_min * v_min + 2.0 * a_dec * max(0.0, s - 0.10)))
        vx = self._vertex_track(a_dec) if self._gp('vertex_turn', 'off') != 'off' else None
        if vx is not None:
            v_lim = min(v_lim, vx['v_lim'])
        v = max(min(v_min, v_lim), min(v_lim, node.v_cmd + a_acc * dt))
        v = max(v, node.v_cmd - 1.0 * dt)

        # pure pursuit
        ld = gp('lookahead_min').value + gp('lookahead_gain').value * v
        if vx is not None and vx.get('ld') is not None:
            ld = vx['ld']
        k_ld = self._gp('lookahead_kappa', 0.0)
        if k_ld > 0.0:
            # phase 5 option: in a sustained tight curve the lookahead is at most k / kappa (pure pursuit
            # with ld > R collapses into the r 0.09 m teardrop loop and leaves it pointing the wrong way)
            kc = curve_kappa(rp[start:] if len(rp) - start >= 2 else rp)
            if kc >= 5.0:          # R <= 0.2 m only: mm path noise on a straight reads 1-3 1/m
                ld = max(0.04, min(ld, k_ld / kc))
        tgt = rp[-1]
        for p in rp[start:]:
            if math.hypot(p[0], p[1]) >= ld:
                tgt = p
                break
        if vx is not None and vx.get('line') is not None:
            # approach: target on the incoming line ld ahead of the axle's foot point (not on the
            # outgoing leg: pure pursuit would cut the corner from ld before the vertex)
            F, din = vx['line']
            tgt = (F[0] + din[0] * ld, F[1] + din[1] * ld)
        d2 = max(1e-4, tgt[0] ** 2 + tgt[1] ** 2)
        alpha = math.atan2(tgt[1], tgt[0])
        if abs(alpha) > math.radians(60):
            # sharp corner or target beside / behind: turn on the spot (sharp_turn_v 0) until the
            # path is ahead again. Creeping forward here (the old v_min) drew small circles
            # around a target that stayed beside the robot.
            v = min(v, gp('sharp_turn_v').value)
            w = 2.5 * alpha
        else:
            w = 2.0 * v * tgt[1] / d2
        # PID trim on the cross-track error of the path at the robot (team role 3 tuning;
        # all gains 0 = plain pure pursuit, the original behaviour)
        kp, ki, kd = gp('pid_kp').value, gp('pid_ki').value, gp('pid_kd').value
        if kp or ki or kd:
            e = min(rp, key=lambda p: p[0] * p[0] + p[1] * p[1])[1]      # + = path left of the axle
            self.e_int = max(-0.2, min(0.2, getattr(self, 'e_int', 0.0) + e * dt))
            prev = getattr(self, 'e_prev', None)
            de = 0.0 if prev is None else (e - prev) / max(dt, 1e-3)
            self.e_prev = e
            w += kp * e + ki * self.e_int + kd * de
        w = max(-w_max, min(w_max, w))
        return v, w

    # ---- control phase 5: vertex turn (control/segment.py) ------------------------
    def _gp(self, name, default):
        try:
            return self.node.get_parameter(name).value
        except Exception:          # parameter not declared (older node)
            return default

    def _vertex_cfg(self):
        gp = self.node.get_parameter
        cap = self._gp('wheel_limit', 0.0) or 0.24
        R = gp('vertex_radius').value
        return dict(mode=gp('vertex_turn').value, chord=gp('vertex_chord').value, min_deg=gp('vertex_min_deg').value,
                    detect_max=0.8, forget_s=1.0, stop_off=gp('vertex_stop_off').value, R=R,
                    v_arc=min(gp('vertex_v').value, cap / (1.0 + L_HALF / R)), w=min(gp('vertex_w').value, cap / L_HALF),
                    exit=math.radians(gp('vertex_exit_deg').value), ld=gp('vertex_lookahead').value,
                    v_v=gp('vertex_v').value, engage=gp('vertex_engage').value)

    def _vertex_pre(self, rp):
        """Vertex memory update; the turn itself (pivot / arc) bypasses path tracking. -> (v, w) or None."""
        pose = getattr(self.node, 'pose', None)
        if pose is None:
            return None
        cfg = self._vertex_cfg()
        vt, t = self.vt, self.t_acc
        if getattr(self.node, 't_point', None) is not None and vt.state != 'turn':
            vt.mem, vt.state = None, 'idle'      # the finish T is accepted: the finish stop takes over
            return None
        if vt.state != 'turn' and len(rp) >= 2:
            vt.observe(rp, pose, t, cfg)
        if vt.mem is None:
            vt.state = 'idle'
            return None
        Vr, din, d_along, lat = vt.geometry(pose)
        mode = cfg['mode']
        if vt.state == 'turn':
            herr = wrap(vt.mem['hout'] - pose[2])
            if abs(herr) < cfg['exit'] or t - vt.t_turn > 4.0 or herr * vt.mem['turn'] < -0.2:
                vt.done = (vt.mem['V'], t)
                vt.mem, vt.state = None, 'idle'
                self._info(f'vertex: turn done (heading error {math.degrees(herr):+.0f} deg, {t - vt.t_turn:.1f} s)')
                return None
            if mode == 'pivot':
                w = math.copysign(min(cfg['w'], max(0.5, 3.0 * abs(herr))), herr)
                return 0.0, w
            return cfg['v_arc'], math.copysign(cfg['v_arc'] / cfg['R'], vt.mem['turn'])
        if d_along < -0.10 or (mode == 'short' and d_along < -0.03):
            vt.done = (vt.mem['V'], t)          # passed it
            vt.mem, vt.state = None, 'idle'
            return None
        if mode in ('pivot', 'arc'):
            if vt.state == 'idle' and d_along <= cfg['engage'] and abs(lat) < 0.08 and vt.mem.get('n', 1) >= 3:
                vt.state = 'approach'
            if vt.state == 'approach':
                if mode == 'pivot':
                    go = d_along <= -cfg['stop_off'] + 0.003
                else:
                    go = d_along <= cfg['R'] * math.tan(0.5 * abs(vt.mem['turn'])) + 0.06 * cfg['v_arc']
                if go and not self._path_turns_at(rp, pose):
                    # the path the robot follows now does not go the outgoing way near V (a branch shown for
                    # a few frames at a crossing, sim c4a nm2 seed 2): no blind turn, back to path tracking
                    self._info(f"vertex: {mode} turn {math.degrees(vt.mem['turn']):+.0f} deg dropped "
                               f"(the path no longer turns there, at {d_along:+.3f} m)")
                    vt.done = (vt.mem['V'], t)
                    vt.mem, vt.state = None, 'idle'
                    return None
                if go and abs(lat) > 0.04:
                    # not on the incoming line at the turn point: the remembered vertex does not fit what
                    # the robot is following; no blind turn, back to path tracking
                    self._info(f"vertex: {mode} turn {math.degrees(vt.mem['turn']):+.0f} deg dropped "
                               f"(lateral {lat:+.3f} m at {d_along:+.3f} m)")
                    vt.done = (vt.mem['V'], t)
                    vt.mem, vt.state = None, 'idle'
                    return None
                if go:
                    vt.state, vt.t_turn = 'turn', t
                    self._info(f"vertex: {mode} turn {math.degrees(vt.mem['turn']):+.0f} deg at "
                               f"{d_along:+.3f} m (lateral {lat:+.3f} m)")
                    return self._vertex_pre(rp)
        return None

    def _path_turns_at(self, rp, pose, near=0.15, chord=0.03, tol_deg=30.0):
        """The current path runs along the remembered outgoing direction (within tol_deg) somewhere within
        `near` m of V. A path straight on through a crossing or into the other branch of a T does not;
        the real corner does even when the planner draws its outgoing leg a few cm off the remembered V
        (sim nm2 C1: 6 cm, drawn from the robot's position).
        It must do so as its next move: within |V| + near of path length from the robot. A path that first
        goes round the teardrop loop and passes V outward only on its way out does not turn here (sim c5ax
        nm0, odom drift: the remembered stem -> west turn at the neck passed on that exit leg 0.5 m further
        on and skipped the loop)."""
        m = self.vt.mem
        if m is None or len(rp) < 2:
            return False
        Vr = self.vt.to_robot(pose, m['V'])
        a = m['hout'] - pose[2]
        P = resample(rp, 0.01)
        k = max(1, int(round(chord / 0.01)))
        if len(P) <= k:
            return False
        d = P[k:] - P[:-k]
        mid = 0.5 * (P[k:] + P[:-k])
        close = (mid[:, 0] - Vr[0]) ** 2 + (mid[:, 1] - Vr[1]) ** 2 < near * near
        along = (d[:, 0] * math.cos(a) + d[:, 1] * math.sin(a)) > math.cos(math.radians(tol_deg)) * np.hypot(d[:, 0], d[:, 1])
        i0 = int(np.argmin(P[:11, 0] ** 2 + P[:11, 1] ** 2))           # the path point at the robot (path starts there)
        s_mid = (np.arange(len(mid)) + 0.5 * k - i0) * 0.01             # path length robot -> chord middle
        soon = s_mid <= math.hypot(Vr[0], Vr[1]) + near
        return bool(np.any(close & along & soon))

    def _vertex_cut(self, rp):
        """Index of the path point at the remembered vertex (None: no vertex / not on this path)."""
        vt = self.vt
        pose = getattr(self.node, 'pose', None)
        if vt.mem is None or pose is None or len(rp) < 2:
            return None
        Vr = vt.to_robot(pose, vt.mem['V'])
        d2 = [(p[0] - Vr[0]) ** 2 + (p[1] - Vr[1]) ** 2 for p in rp]
        k = min(range(len(rp)), key=d2.__getitem__)
        return max(1, k) if d2[k] < 0.06 ** 2 else None

    def _vertex_track(self, a_dec):
        """Speed limit / lookahead / incoming-line target while a vertex is remembered ahead."""
        vt = self.vt
        pose = getattr(self.node, 'pose', None)
        if vt.mem is None or pose is None:
            return None
        cfg = self._vertex_cfg()
        Vr, din, d_along, lat = vt.geometry(pose)
        out = {'v_lim': 9.0}
        mode = cfg['mode']
        if mode == 'pivot':
            d = d_along + cfg['stop_off']
            out['v_lim'] = 0.0 if d <= 0.003 else max(0.03, math.sqrt(2.0 * a_dec * d))
        elif mode == 'arc':
            d = d_along - cfg['R'] * math.tan(0.5 * abs(vt.mem['turn']))
            out['v_lim'] = math.sqrt(cfg['v_arc'] ** 2 + 2.0 * a_dec * max(0.0, d - 0.03))
        else:
            out['v_lim'] = math.sqrt(cfg['v_v'] ** 2 + 2.0 * a_dec * max(0.0, d_along - 0.05))
            if d_along < 0.30:
                out['ld'] = cfg['ld']
        if vt.state == 'approach':
            F = (Vr[0] - din[0] * d_along, Vr[1] - din[1] * d_along)
            out['line'] = (F, din)
        return out

    def _info(self, msg):
        log = getattr(self.node, 'get_logger', None)
        if log is not None:
            log().info(msg)
