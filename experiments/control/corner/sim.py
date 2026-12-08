#!/usr/bin/env python3
"""Closed-loop lap simulator on a bag's reference line, driving the package's real control code.

    plant       wheel-level: (v, w) -> wheel speeds -> command delay -> first-order lag with a per-wheel
                acceleration limit -> saturation at v_wheel_max -> (v, w); yaw rate scaled by w_scale (skid)
    perception  the camera footprint (x_near..x_far ahead of the axle, widening sideways) marks reference
                points seen; every frame (30 Hz, after `latency`) the path handed to control is the
                reference line from the axle's foot point forward, at most path_len long, cut at the first
                point not seen yet (end 'open', else 'len'); the finish T (after t_min_travel) gives 't'
                and t_point. Optional smooth lateral noise per frame (noise_cm).
    control     ctrl_host.MockNode = node_core.ControlLoop + control.RuleController with the robot's yaml
                overlays; /lf/pose arrives at 20 Hz (pose_period) with pose_latency.

Ground truth (the reference line) is used only here, to make paths and to grade (rule R1).

  python3 experiments/control/corner/sim.py GT.npz --finish-s 13.95 [--set vertex_turn=pivot ...]
"""
import argparse
import math
import sys
from dataclasses import dataclass, field, asdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ctrl_host import MockNode, P6_04_OVERLAYS  # noqa: E402

B = 0.1435            # half track [m]
BODY_BACK = 0.0645    # body centre behind the axle [m]


@dataclass
class Plant:
    delay: float = 0.08          # command -> wheel response dead time [s]
    tau: float = 0.04            # wheel speed first-order lag [s]
    a_wheel: float = 1.2         # per-wheel acceleration limit [m/s^2]
    v_wheel_max: float = 0.265   # wheel speed saturation [m/s]
    w_scale: float = 1.0         # yaw rate actually achieved / wheel kinematics (skid on turns)
    gain: float = 0.955          # wheel speed reached / commanded (P6_04: odom distance / integral of cmd v
                                 # 0.955, straights 0.246 of 0.26, yaw rate slope 0.94)


@dataclass
class Percep:
    x_near: float = 0.35         # nearest ground the camera writes [m ahead of the axle]
    x_far: float = 1.1           # x_far_flat
    y_half0: float = 0.15        # footprint half width at the axle line [m]
    y_slope: float = 0.55        # half width growth per m ahead
    y_half_max: float = 0.8
    latency: float = 0.10        # image capture -> path at control [s]
    period: float = 1.0 / 30.0
    path_len: float = 0.95       # planner path length from the robot [m]
    step: float = 0.02           # path point spacing [m]
    t_min_travel: float = 10.0   # judge.t_min_travel: no finish before this travel [m]
    noise_cm: float = 0.0        # per-frame smooth lateral path noise (1 sigma) [cm]
    noise_len: float = 0.25      # correlation length of that noise along the path [m]
    # 'gt': paths cut from the reference line (clean shapes); 'bag': the real planner paths of the bag,
    # picked by track position (the path recorded when the real robot's foot point was nearest the
    # simulated one): real rounded / noisy corner shapes, open ends and the finish T as the robot saw them
    mode: str = 'bag'


@dataclass
class SimCfg:
    dt: float = 0.005
    t_max: float = 240.0
    pose_period: float = 0.05
    pose_latency: float = 0.01
    lost_lat: float = 0.25       # |lateral| beyond this for lost_s = left the line
    lost_s: float = 1.0
    plant: Plant = field(default_factory=Plant)
    percep: Percep = field(default_factory=Percep)


class Reference:
    """The reference polyline (1 cm spacing) with an ordered foot-point search."""

    def __init__(self, gt, finish_s):
        d = np.hypot(*np.diff(gt, axis=0).T)
        self.P = gt
        self.s = np.r_[0.0, np.cumsum(d)]
        self.L = self.s[-1]
        self.finish_s = finish_s
        self.i_fin = int(np.searchsorted(self.s, finish_s))
        self.k = 0

    def foot(self, x, y, back=30, fwd=80):
        """(index, signed lateral +left, s) of the foot point near the last one (keeps the order through
        crossings and the loop)."""
        P = self.P
        a, b = max(0, self.k - back), min(len(P) - 1, self.k + fwd)
        seg = P[a:b + 1]
        j = int(np.argmin((seg[:, 0] - x) ** 2 + (seg[:, 1] - y) ** 2)) + a
        self.k = j
        best = None
        for i in (j - 1, j):
            if i < 0 or i + 1 >= len(P):
                continue
            u = P[i + 1] - P[i]
            L2 = float(u @ u)
            t = min(1.0, max(0.0, ((x - P[i, 0]) * u[0] + (y - P[i, 1]) * u[1]) / L2))
            fx, fy = P[i, 0] + t * u[0], P[i, 1] + t * u[1]
            dd = math.hypot(x - fx, y - fy)
            if best is None or dd < best[0]:
                sign = 1.0 if (u[0] * (y - P[i, 1]) - u[1] * (x - P[i, 0])) >= 0 else -1.0
                best = (dd, sign * dd, self.s[i] + t * math.sqrt(L2), i)
        return best[3], best[1], best[2]


def lat_to(P, s_arr, x, y, k_hint, back=40, fwd=40):
    """Signed lateral of (x, y) to polyline P searching around index k_hint (no state)."""
    a, b = max(0, k_hint - back), min(len(P) - 1, k_hint + fwd)
    seg = P[a:b + 1]
    j = int(np.argmin((seg[:, 0] - x) ** 2 + (seg[:, 1] - y) ** 2)) + a
    best = None
    for i in (j - 1, j):
        if i < 0 or i + 1 >= len(P):
            continue
        u = P[i + 1] - P[i]
        L2 = float(u @ u)
        t = min(1.0, max(0.0, ((x - P[i, 0]) * u[0] + (y - P[i, 1]) * u[1]) / L2))
        fx, fy = P[i, 0] + t * u[0], P[i, 1] + t * u[1]
        dd = math.hypot(x - fx, y - fy)
        if best is None or dd < best[0]:
            sign = 1.0 if (u[0] * (y - P[i, 1]) - u[1] * (x - P[i, 0])) >= 0 else -1.0
            best = (dd, sign * dd)
    return best[1]


def bag_path_library(run, gt, finish_s):
    """[(s_bag, pts odom Nx2, end_state, t_point)] of a bag's /lf/path, s_bag = the real robot's foot point
    on the reference when the path arrived (monotonic: max so far)."""
    ref = Reference(gt, finish_s)
    pose = run['pose']
    s_pose = np.array([ref.foot(x, y)[2] for x, y in pose[:, 2:4]])
    s_pose = np.maximum.accumulate(s_pose)
    lib = []
    for t, pts, end, tp in run['paths']:
        i = int(np.searchsorted(pose[:, 0], t)) - 1
        if i < 0 or len(pts) < 2:
            continue
        lib.append((float(s_pose[i]), np.asarray(pts, np.float64), end, tp))
    return lib


class Sim:
    def __init__(self, gt, finish_s, overlays=P6_04_OVERLAYS, override=None, cfg=None, seed=0, start=None,
                 bag_lib=None):
        self.cfg = cfg or SimCfg()
        self.ref = Reference(gt, finish_s)
        self.lib = bag_lib
        if self.cfg.percep.mode == 'bag':
            if not bag_lib:
                raise ValueError("percep.mode 'bag' needs bag_lib (bag_path_library)")
            self.lib_s = np.array([q[0] for q in bag_lib])
            self.lib_k = 0
        self.rng = np.random.default_rng(seed)
        ov = {'start_hold_s': 0.0}
        ov.update(override or {})
        self.node = MockNode(overlays, ov)
        P = self.ref.P
        if start is None:
            h = math.atan2(P[5, 1] - P[0, 1], P[5, 0] - P[0, 0])
            start = (P[0, 0], P[0, 1], h)
        self.x, self.y, self.yaw = start
        self.seen = np.zeros(len(P), bool)

    # -- perception -----------------------------------------------------------------
    def _mark_seen(self, pose):
        pc = self.cfg.percep
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        k = self.ref.k
        a, b = max(0, k - 50), min(len(self.ref.P), k + 260)
        Q = self.ref.P[a:b]
        dx, dy = Q[:, 0] - x, Q[:, 1] - y
        rx, ry = c * dx + s * dy, -s * dx + c * dy
        half = np.minimum(pc.y_half_max, pc.y_half0 + pc.y_slope * rx)
        inside = (rx >= pc.x_near) & (rx <= pc.x_far) & (np.abs(ry) <= half)
        self.seen[a:b] |= inside

    def _bag_path(self, pose, travel):
        """The bag path recorded where the real robot's foot point was nearest this one (never going back)."""
        s_now = self.ref.s[self.ref.foot(pose[0], pose[1])[0]]
        k = self.lib_k
        while k + 1 < len(self.lib_s) and self.lib_s[k + 1] <= s_now:
            k += 1
        self.lib_k = k
        _, pts, end, tp = self.lib[k]
        if tp is not None and travel < self.cfg.percep.t_min_travel - 0.3:
            tp = None             # a faster lap reaches the T region earlier in travel only if it cuts more
        return pts, end, tp

    def _make_path(self, pose, travel):
        pc = self.cfg.percep
        ref = self.ref
        if pc.mode == 'bag':
            return self._bag_path(pose, travel)
        i0, _, _ = ref.foot(pose[0], pose[1])
        n = int(round(pc.path_len / 0.01))
        i1 = min(len(ref.P) - 1, i0 + n)
        end = 'len'
        seen = self.seen[i0:i1 + 1].copy()
        # blind zone: the planner bridges from the axle to the first seen line within x_near + 5 cm
        # (the start, or after a search turn); the path is cut at the first point never seen after that
        nb = int(round((pc.x_near + 0.05) / 0.01))
        first = np.nonzero(seen[:nb + 1])[0]
        if len(first):
            seen[:first[0]] = True
        uns = np.nonzero(~seen)[0]
        if len(uns):
            i1 = i0 + int(uns[0]) - 1
            end = 'open'
        tp = None
        if ref.i_fin <= i1 and i0 <= ref.i_fin and travel >= pc.t_min_travel:
            i1 = ref.i_fin
            end = 't'
            tp = tuple(ref.P[ref.i_fin])
        if i1 - i0 < 2:
            return [], 'open', None
        st = max(1, int(round(pc.step / 0.01)))
        idx = np.arange(i0, i1 + 1, st)
        if idx[-1] != i1:
            idx = np.r_[idx, i1]
        pts = ref.P[idx].copy()
        if pc.noise_cm > 0.0 and len(pts) >= 3:
            ss = ref.s[idx] - ref.s[idx[0]]
            m = max(2, int(ss[-1] / pc.noise_len) + 2)
            knots = self.rng.normal(0.0, pc.noise_cm * 0.01, m)
            nrm = np.interp(ss, np.linspace(0.0, ss[-1] + 1e-9, m), knots)
            d = np.gradient(pts, axis=0)
            d /= np.maximum(1e-9, np.hypot(d[:, 0], d[:, 1]))[:, None]
            pts += np.c_[-d[:, 1], d[:, 0]] * nrm[:, None]
        return pts, end, tp

    # -- run ------------------------------------------------------------------------
    def run(self, record=True):
        cfg, pl, pc = self.cfg, self.cfg.plant, self.cfg.percep
        node = self.node
        dt = cfg.dt
        n_delay = max(0, int(round(pl.delay / dt)))
        buf = [(0.0, 0.0)] * (n_delay + 1)
        vl = vr = 0.0
        travel = 0.0
        t = 0.0
        t_ctrl = t_pose = t_frame = 0.0
        pose_hist = []                 # (t, x, y, yaw, travel) for latency lookups
        pending_paths = []             # (t_due, pts, end, tp)
        pending_pose = []
        cmd = (0.0, 0.0)
        rec = []
        lost_t = 0.0
        status = 'timeout'
        t_move = None
        P, S = self.ref.P, self.ref.s
        while t < cfg.t_max:
            pose_hist.append((t, self.x, self.y, self.yaw, travel))
            if len(pose_hist) > 400:
                del pose_hist[:100]
            # camera frame: seen from the pose `latency` ago, path delivered now
            if t >= t_frame:
                t_frame += pc.period
                old = pose_hist[max(0, len(pose_hist) - 1 - int(round(pc.latency / dt)))]
                self._mark_seen(old[1:4])
                pts, end, tp = self._make_path(old[1:4], old[4])
                pending_paths.append((t + 0.0, pts, end, tp))
            while pending_paths and pending_paths[0][0] <= t:
                _, pts, end, tp = pending_paths.pop(0)
                node.t = t
                node.set_path(pts, end, tp)
            if t >= t_pose:
                t_pose += cfg.pose_period
                pending_pose.append((t + cfg.pose_latency, self.x, self.y, self.yaw, travel))
            while pending_pose and pending_pose[0][0] <= t:
                _, px, py, pyaw, ptr = pending_pose.pop(0)
                node.t = t
                node.set_pose(px, py, pyaw, ptr)
            if t >= t_ctrl:
                t_ctrl += 0.02
                r = node.tick(t)
                if r is not None:
                    cmd = r
                if t_move is None and abs(cmd[0]) + abs(cmd[1]) > 1e-4:
                    t_move = t
                if node.done:
                    status = 'finish'
                    break
            # plant
            buf.append(cmd)
            cv, cw = buf.pop(0)
            tl, tr = (cv - B * cw) * pl.gain, (cv + B * cw) * pl.gain
            al = pl.a_wheel * dt
            for side in (0, 1):
                tgt = tl if side == 0 else tr
                cur = vl if side == 0 else vr
                step = (tgt - cur) * (dt / (pl.tau + dt))
                step = max(-al, min(al, step))
                cur = max(-pl.v_wheel_max, min(pl.v_wheel_max, cur + step))
                if side == 0:
                    vl = cur
                else:
                    vr = cur
            v = 0.5 * (vl + vr)
            w = (vr - vl) / (2.0 * B) * pl.w_scale
            self.yaw += w * dt
            self.x += v * math.cos(self.yaw) * dt
            self.y += v * math.sin(self.yaw) * dt
            travel += abs(v) * dt
            t += dt
            k, lat, s_ref = self.ref.foot(self.x, self.y)
            bx, by = self.x - BODY_BACK * math.cos(self.yaw), self.y - BODY_BACK * math.sin(self.yaw)
            lat_b = lat_to(P, S, bx, by, k)
            if record and int(round(t / dt)) % 4 == 0:
                rec.append((t, self.x, self.y, self.yaw, v, w, cmd[0], cmd[1], s_ref, lat, lat_b, travel))
            if abs(lat) > cfg.lost_lat:
                lost_t += dt
                if lost_t > cfg.lost_s:
                    status = 'lost'
                    break
            else:
                lost_t = 0.0
        rec = np.array(rec)
        return dict(status=status, t_move=t_move, t_end=t, trace=rec, log=node.log)


COLS = ['t', 'x', 'y', 'yaw', 'v', 'w', 'v_cmd', 'w_cmd', 's', 'lat', 'lat_body', 'travel']


def metrics(out, ref_len, n_sections=14, s_end=None):
    """Lap time, mean / max |lateral| (axle and body centre), per-section means over equal-length sections."""
    tr = out['trace']
    if len(tr) == 0 or out['t_move'] is None:
        return dict(status=out['status'], lap=np.nan)
    m = tr[:, 0] >= out['t_move']
    tr = tr[m]
    s, lat, latb = tr[:, 8], np.abs(tr[:, 9]), np.abs(tr[:, 10])
    s_end = s_end or ref_len
    edges = np.linspace(0.0, s_end, n_sections + 1)
    sec, secb = [], []
    for a, b in zip(edges[:-1], edges[1:]):
        k = (s >= a) & (s < b)
        sec.append(float(lat[k].mean() * 100) if k.sum() > 5 else np.nan)
        secb.append(float(latb[k].mean() * 100) if k.sum() > 5 else np.nan)
    return dict(status=out['status'], lap=float(out['t_end'] - out['t_move']) if out['status'] == 'finish' else np.nan,
                t_run=float(out['t_end'] - out['t_move']), s_reached=float(s.max()),
                lat_mean=float(lat.mean() * 100), lat_p95=float(np.percentile(lat, 95) * 100),
                lat_max=float(lat.max() * 100), body_mean=float(latb.mean() * 100), body_max=float(latb.max() * 100),
                sec=sec, sec_body=secb, sec_over2=int(np.sum(np.array(sec) > 2.0)),
                sec_worst=float(np.nanmax(sec)))


def main():
    from replay import parse_set
    ap = argparse.ArgumentParser()
    ap.add_argument('gt')
    ap.add_argument('--finish-s', type=float, required=True)
    ap.add_argument('--set', nargs='*')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--noise', type=float, default=0.0)
    a = ap.parse_args()
    gt = np.load(a.gt)['gt']
    cfg = SimCfg()
    cfg.percep.noise_cm = a.noise
    sim = Sim(gt, a.finish_s, override=parse_set(a.set), cfg=cfg, seed=a.seed)
    out = sim.run()
    mm = metrics(out, sim.ref.L, s_end=a.finish_s)
    print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in mm.items() if k not in ('sec', 'sec_body')})


if __name__ == '__main__':
    main()
