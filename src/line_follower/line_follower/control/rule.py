"""Rule-based control: pure pursuit + curvature speed limit (original user algorithm).

Owner: rule-based teammate. Moved verbatim from FollowerNode.control(); behaviour is
unchanged. Tune via the node parameters (v_max, a_lat, lookahead_* ...).
"""
import math

from .base import Controller


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RuleController(Controller):
    def reset(self):
        self.e_int, self.e_prev = 0.0, None
        self.stability, self.stab_state = 0.0, 'stable'

    def __init__(self, node):
        super().__init__(node)
        self.stability, self.stab_state = 0.0, 'stable'

    @staticmethod
    def _target(rp, ld):
        for p in rp:
            if math.hypot(p[0], p[1]) >= ld:
                return p
        return rp[-1]

    def compute(self, rp, dt):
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
        for b in rp[1:]:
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
        if abs(node.pitch_f) > math.radians(3.0):
            v_lim = min(v_lim, gp('v_hill').value)
        # do not outrun what has been seen (unless the path ends at the finish T)
        if node.t_point is not None:
            d = math.hypot(*node.to_robot(*node.t_point))
            v_lim = min(v_lim, math.sqrt(2.0 * a_dec * max(0.0, d - 0.01)) + 0.04)
        elif node.path_end == 'open':
            v_lim = min(v_lim, math.sqrt(v_min * v_min + 2.0 * a_dec * max(0.0, s - 0.10)))

        # stability S (same rule as the C++ tracker, spec 7): rises at once, decays with a
        # speed-dependent time constant; gates acceleration only when stab_gate is on
        v_prev, w_prev = node.v_cmd, node.w_cmd
        a_prev = math.atan2(*reversed(self._target(rp, gp('lookahead_min').value
                                                   + gp('lookahead_gain').value * v_prev)))
        s_raw = max(v_prev * abs(w_prev) / max(1e-6, gp('stab_a_ref').value),
                    abs(a_prev) / max(1e-6, math.radians(gp('stab_alpha_ref_deg').value))
                    * min(1.0, v_prev / max(1e-6, gp('stab_heading_v_ref').value)))
        t_lo, t_hi = gp('stab_tau_low').value, gp('stab_tau_high').value
        tau = max(1e-6, t_lo + (t_hi - t_lo) * min(1.0, max(0.0, v_prev / max(1e-6, v_max))))
        self.stability = max(s_raw, self.stability * math.exp(-dt / tau))
        s_lo, s_hi = gp('stab_lo').value, gp('stab_hi').value
        self.stab_state = ('unstable' if self.stability >= s_hi else
                           'settling' if self.stability >= s_lo else 'stable')
        floor_v = min(v_min, v_lim)
        v_acc = max(floor_v, min(v_lim, v_prev + a_acc * dt))
        if gp('stab_gate').value:
            if self.stab_state == 'unstable':
                v = max(floor_v, min(v_lim, v_prev - gp('stab_dec').value * dt))
            elif self.stab_state == 'settling':
                v = max(floor_v, min(v_lim, v_prev))
            else:
                v = v_acc
            # free-speed band: slow motion is never gated
            v = max(v, min(v_lim, v_prev + a_acc * dt, gp('stab_v_free').value))
        else:
            v = v_acc
        v = max(v, node.v_cmd - 1.0 * dt)

        # pure pursuit
        tgt = self._target(rp, gp('lookahead_min').value + gp('lookahead_gain').value * v)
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
