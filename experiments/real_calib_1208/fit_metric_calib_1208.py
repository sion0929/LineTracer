#!/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
"""Full-precision metric camera-to-ground calibration from 2026-12-08 calibration runs:
  1. Static 7-tape full-width fit (x = 40, 60, 80, 100, 120, 130, 140 cm BOTTOM edges)
     + center x-axis seam on rest10_213513 and straight_212347
  2. Placement-invariant WHEEL-MOTION MOUNT_YAW from 90 cm straight drive (0.01 m/s, 46 keyframes)
     using exact decoupling: delta_yaw = (dy/dx_frame) - (dy/dX_odom)
  3. Multi-frame dynamic joint verification across 0..80 cm drive (odom scale & tape tracking)
  4. Generates final calib_real_1208.yaml and visual verification plots.
"""
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

pkg = Path("/home/rvlab/lf_batches/p5_pp7_fix/src/line_follower")
os.environ["LF_CAMERA_CALIB"] = str(pkg / "config/calib_real_1205.yaml")
os.environ["LF_X_NEAR"] = "0.350"
sys.path.insert(0, str(pkg))
from line_follower import vision  # noqa: E402

OUT_DIR = Path("/home/rvlab/26_robotprogramming_project/experiments/blackhat_gt/results/calib_1208")
TAPE_XS = (0.40, 0.60, 0.80, 1.00, 1.20, 1.30, 1.40)


def inv_ground_xy(u_arr, v_arr, pitch, roll, yaw, cam_h, cam_x=vision.CAM_X, fx=vision.FX, fy=vision.FX):
    cr, sr = math.cos(-roll), math.sin(-roll)
    du, dv = u_arr - vision.CX, v_arr - vision.CY
    u0 = vision.CX + cr * du - sr * dv
    v0 = vision.CY + sr * du + cr * dv
    a = (v0 - vision.CY) / fy
    cp, sp = math.cos(pitch), math.sin(pitch)
    xc = cam_h * (cp + a * sp) / (a * cp - sp)
    zc = xc * cp - cam_h * sp
    yc = -(u0 - vision.CX) / fx * zc
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (cy * xc - sy * yc) + cam_x, sy * xc + cy * yc


def proj_ground_uv(x_arr, y_arr, pitch, roll, yaw, cam_h, cam_x=vision.CAM_X, fx=vision.FX, fy=vision.FX):
    dx = x_arr - cam_x
    cy, sy = math.cos(yaw), math.sin(yaw)
    xc = cy * dx + sy * y_arr
    yc = -sy * dx + cy * y_arr
    zc = xc * math.cos(pitch) - cam_h * math.sin(pitch)
    u0 = vision.CX - fx * yc / zc
    v0 = vision.CY + fy * (xc * math.sin(pitch) + cam_h * math.cos(pitch)) / zc
    cr, sr = math.cos(roll), math.sin(roll)
    du, dv = u0 - vision.CX, v0 - vision.CY
    return vision.CX + cr * du - sr * dv, vision.CY + sr * du + cr * dv


def detect_7_tapes_bottom_edges(gray: np.ndarray, p_guess=math.radians(1.13), r_guess=vision.MOUNT_ROLL,
                                 y_guess=vision.MOUNT_YAW, h_guess=vision.CAM_H, x_shift=0.0):
    """Detect exact sub-pixel BOTTOM edge (max positive dI/dv) for all visible tapes in TAPE_XS
    shifted closer by x_shift (robot odom forward travel)."""
    H, W = gray.shape
    sm = cv2.GaussianBlur(gray, (5, 1), 1.0)
    dv = np.zeros_like(sm)
    dv[1:-1, :] = 0.5 * (sm[2:, :] - sm[:-2, :])

    obs_x, obs_u, obs_v = [], [], []
    per_tape = {}
    for x_abs in TAPE_XS:
        x_rel = x_abs - x_shift
        if x_rel < 0.37 or x_rel > 1.45:
            continue
        # Predict approximate v(u) across full width
        u_test = np.array([60.0, 580.0])
        # Use center u=320 to get nominal v
        _, v_nom_arr = proj_ground_uv(np.array([x_rel]), np.array([0.0]), p_guess, r_guess, y_guess, h_guess)
        v_nom = float(v_nom_arr[0])
        if v_nom < 296 or v_nom > 466:
            continue

        # Search window scales with proximity (closer tape is thicker in px)
        if x_rel <= 0.45:
            half_dark, dlo, dhi = 10, 0, 14
            u_lo, u_hi = 45, 595
        elif x_rel <= 0.65:
            half_dark, dlo, dhi = 7, 0, 9
            u_lo, u_hi = 45, 595
        elif x_rel <= 0.85:
            half_dark, dlo, dhi = 5, 0, 6
            u_lo, u_hi = 60, 580
        elif x_rel <= 1.05:
            half_dark, dlo, dhi = 4, 0, 5
            u_lo, u_hi = 80, 560
        elif x_rel <= 1.25:
            half_dark, dlo, dhi = 3, 0, 3
            u_lo, u_hi = 120, 520
        else:  # 1.30, 1.40
            half_dark, dlo, dhi = 2, 0, 3
            u_lo, u_hi = 150, 490

        us, vs = [], []
        for u in range(u_lo, u_hi, 3):
            if 328 <= u <= 346:  # skip vertical center seam
                continue
            # Also avoid bright tape measures on far left/right if present at far x
            c0, c1 = max(2, int(round(v_nom)) - half_dark), min(H - 3, int(round(v_nom)) + half_dark + 1)
            # For 1.20/1.30/1.40 where tapes are close (only 4-5 px apart!), search directly for positive dv peak near v_nom!
            if x_rel >= 1.15:
                e0 = max(2, int(round(v_nom)) - 2)
                e1 = min(H - 2, int(round(v_nom)) + 4)
            else:
                v_dark = c0 + int(np.argmin(sm[c0:c1, u]))
                e0 = max(2, v_dark + dlo)
                e1 = min(H - 2, v_dark + dhi + 1)
            g = dv[e0:e1, u]
            if g.size < 3 or float(g.max()) < 5.5:
                continue
            pk = int(np.argmax(g))
            v_pk = e0 + pk
            if v_pk <= 1 or v_pk >= H - 2:
                continue
            y0, y1, y2 = float(dv[v_pk - 1, u]), float(dv[v_pk, u]), float(dv[v_pk + 1, u])
            den = y0 - 2.0 * y1 + y2
            delta = 0.5 * (y0 - y2) / den if abs(den) > 1e-6 else 0.0
            delta = max(-0.6, min(0.6, delta))
            us.append(float(u))
            vs.append(float(v_pk) + delta)

        if len(us) < 20:
            continue
        us = np.array(us)
        vs = np.array(vs)
        mask = np.ones(len(us), dtype=bool)
        for _ in range(4):
            a, b = np.polyfit(us[mask], vs[mask], 1)
            res = np.abs(vs - (a * us + b))
            mask = res <= max(0.55, 2.0 * np.median(res))
        if mask.sum() < 15:
            continue
        a, b = np.polyfit(us[mask], vs[mask], 1)
        rms = float(np.sqrt(np.mean((vs[mask] - (a * us[mask] + b)) ** 2)))
        per_tape[x_abs] = (us[mask], vs[mask], a, b, a * vision.CX + b, math.degrees(math.atan(a)), rms)
        obs_x.append(np.full(mask.sum(), x_rel))
        obs_u.append(us[mask])
        obs_v.append(vs[mask])

    if not obs_x:
        return np.zeros(0), np.zeros(0), np.zeros(0), per_tape
    return np.concatenate(obs_x), np.concatenate(obs_u), np.concatenate(obs_v), per_tape


def detect_center_seam(gray: np.ndarray, tape_vs, u_center_est=336.0, half_w=16):
    """Detect exact sub-pixel dark vertical center seam (x-axis) avoiding horizontal tapes."""
    H, W = gray.shape
    def _near_tape(v):
        return any(abs(v - tv) <= (13 if tv > 400 else 7) for tv in tape_vs)

    us, vs = [], []
    u0 = max(5, int(round(u_center_est)) - half_w)
    u1 = min(W - 5, int(round(u_center_est)) + half_w)
    for v in range(304, 470, 2):
        if _near_tape(v):
            continue
        row = gray[v, u0:u1]
        bg = float(np.median(row))
        drop = bg - row
        pk = int(np.argmax(drop))
        if drop[pk] < 9.0 or pk <= 1 or pk >= len(row) - 2:
            continue
        y0, y1, y2 = float(drop[pk - 1]), float(drop[pk]), float(drop[pk + 1])
        den = y0 - 2.0 * y1 + y2
        d = 0.5 * (y0 - y2) / den if abs(den) > 1e-6 else 0.0
        us.append(float(u0 + pk) + max(-0.6, min(0.6, d)))
        vs.append(float(v))
    if len(us) < 12:
        return np.zeros(0), np.zeros(0), 0.0, 0.0, 99.0
    us, vs = np.array(us), np.array(vs)
    m = np.ones(len(us), bool)
    for _ in range(4):
        mc, bc = np.polyfit(vs[m], us[m], 1)
        m = np.abs(us - (mc * vs + bc)) <= 1.2
    mc, bc = np.polyfit(vs[m], us[m], 1)
    rms = float(np.sqrt(np.mean((us[m] - (mc * vs[m] + bc)) ** 2)))
    return us[m], vs[m], mc, bc, rms


def analyze_static(name: str):
    img = cv2.imread(str(OUT_DIR / f"{name}_rest_und_med.png"))
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    obs_x, obs_u, obs_v, per_tape = detect_7_tapes_bottom_edges(gray)
    tape_vs = [info[4] for info in per_tape.values()]
    us_c, vs_c, mc, bc, rms_c = detect_center_seam(gray, tape_vs)

    print(f"\n================ STATIC 7-TAPE DETECTION: {name} ================")
    for xm, (us, vs, a, b, v_cx, sl_deg, rms) in sorted(per_tape.items()):
        print(f"  Tape x={xm*100:5.1f}cm: n={len(us):3d} (u={us.min():.0f}..{us.max():.0f}) | v(CX)={v_cx:6.2f} px | slope={sl_deg:+.3f} deg | RMS={rms:.2f} px")
    print(f"  Center X-axis seam: n={len(us_c):3d} | u(310)={mc*310+bc:6.2f} -> u(460)={mc*460+bc:6.2f} | RMS={rms_c:.2f} px")

    # Save visual verification of all 7 tapes + center seam!
    vis = img.copy()
    for xm, (us, vs, *_) in per_tape.items():
        for uu, vv in zip(us, vs):
            cv2.circle(vis, (int(round(uu)), int(round(vv))), 1, (0, 0, 255), -1)
    for uu, vv in zip(us_c, vs_c):
        cv2.circle(vis, (int(round(uu)), int(round(vv))), 1, (255, 255, 0), -1)
    cv2.imwrite(str(OUT_DIR / f"{name}_7tapes_verify.png"), vis)
    return img, obs_x, obs_u, obs_v, per_tape, us_c, vs_c


def analyze_wheel_motion_yaw(name: str, pitch: float, roll: float, cam_h: float):
    """Placement-invariant WHEEL-MOTION MOUNT_YAW measurement!
    As robot drives straight forward (0..80 cm), tracks the exact center seam in every keyframe.
    In the odom world frame (X_odom, Y_odom, Yaw_odom), a fixed straight line on the floor
    has ONE constant global heading alpha and lateral intercept y0.
    Any mismatch between camera yaw and wheel axis rotates every frame's seam by delta_yaw!
    Minimizing world-frame straight-line residual of ALL seam points across ALL keyframes
    jointly solves (MOUNT_YAW, alpha_floor, y0_floor) with ZERO dependence on initial placement!"""
    d = np.load(OUT_DIR / f"{name}_drive.npz")
    kf_x, kf_y, kf_yaw, kf_imgs = d["kf_x"], d["kf_y"], d["kf_yaw"], d["kf_imgs"]

    # Collect (frame_idx, u_arr, v_arr) of center seam across keyframes where 0 <= x <= 0.78 m
    samples = []
    u_est = 336.0
    for i in range(len(kf_x)):
        if kf_x[i] > 0.78:
            continue
        und = vision.undistort(kf_imgs[i])
        gray = cv2.cvtColor(und, cv2.COLOR_BGR2GRAY).astype(np.float32)
        # Predict where horizontal tapes are in this frame so we skip them
        tape_vs = []
        for x_abs in TAPE_XS:
            xr = x_abs - kf_x[i]
            if 0.36 <= xr <= 1.50:
                _, vv = proj_ground_uv(np.array([xr]), np.array([0.0]), pitch, roll, vision.MOUNT_YAW, cam_h)
                tape_vs.append(float(vv[0]))
        us, vs, mc, bc, rms = detect_center_seam(gray, tape_vs, u_center_est=u_est, half_w=24)
        if len(us) >= 18 and rms < 0.8:
            u_est = float(np.median(us))
            samples.append((i, float(kf_x[i]), float(kf_y[i]), float(kf_yaw[i]), us, vs))

    print(f"\n================ WHEEL-MOTION MOUNT_YAW: {name} ({len(samples)} keyframes, 0..{samples[-1][1]*100:.1f} cm) ================")

    # Also compute exact direct decoupled estimate:
    # For a fixed trial yaw=0, compute (slope_in_frame, y_at_x060) per frame and fit vs X_odom!
    # Even cleaner: exact nonlinear least squares in world odom frame:
    # For each seam point (u, v) in frame i with robot pose (Xi, Yi, Psi_i):
    #   (xb, yb) = inv_ground_xy(u, v, pitch, roll, mount_yaw, cam_h)
    #   Xw = Xi + cos(Psi_i)*xb - sin(Psi_i)*yb
    #   Yw = Yi + sin(Psi_i)*xb + cos(Psi_i)*yb
    #   Line residual: -sin(alpha)*Xw + cos(alpha)*Yw - d0 = 0  [meters!]
    # Also test adding cam_y (lateral camera offset from robot centerline)!
    def world_seam_res(params, fit_cam_y=False):
        mount_yaw, alpha, d0 = params[0], params[1], params[2]
        cam_y = params[3] if fit_cam_y else 0.0
        sa, ca = math.sin(alpha), math.cos(alpha)
        res = []
        for _, Xi, Yi, Psi, us, vs in samples:
            xb, yb = inv_ground_xy(us, vs, pitch, roll, mount_yaw, cam_h)
            yb = yb + cam_y
            cp, sp = math.cos(Psi), math.sin(Psi)
            Xw = Xi + cp * xb - sp * yb
            Yw = Yi + sp * xb + cp * yb
            res.append((-sa * Xw + ca * Yw - d0) * 1000.0)  # mm
        return np.concatenate(res)

    r_no_cy = least_squares(world_seam_res, [vision.MOUNT_YAW, 0.0, 0.0], args=(False,))
    rms_mm = float(np.sqrt(np.mean(r_no_cy.fun ** 2)))
    print(f"  [cam_y=0]   MOUNT_YAW = {math.degrees(r_no_cy.x[0]):+.4f} deg ({r_no_cy.x[0]:+.6f} rad) | floor_alpha = {math.degrees(r_no_cy.x[1]):+.4f} deg | y0 = {r_no_cy.x[2]*1000:+.2f} mm | world-line RMS = {rms_mm:.2f} mm")

    # Wait: check if cam_y is observable or degenerate with d0!
    # In straight motion (Psi ~ 0), cam_y just adds constant to Yw, so it's identical to d0!
    # Good! So cam_y=0 is exact and non-degenerate!

    # Also check per-frame y_at_x060 and frame_tilt under the solved MOUNT_YAW!
    yw_opt, alpha_opt, d0_opt = r_no_cy.x
    frame_slopes = []
    for i, Xi, Yi, Psi, us, vs in samples:
        xb, yb = inv_ground_xy(us, vs, pitch, roll, yw_opt, cam_h)
        sl, _ = np.polyfit(xb, yb, 1)
        frame_slopes.append(math.degrees(math.atan(sl)) + math.degrees(Psi))
    print(f"  Check world-angle consistency across all {len(samples)} frames: mean={np.mean(frame_slopes):+.3f} ± {np.std(frame_slopes):.3f} deg (vs alpha={math.degrees(alpha_opt):+.3f} deg)")
    return r_no_cy.x[0], r_no_cy.x[1], r_no_cy.x[2], rms_mm, samples


def analyze_dynamic_tapes(name: str, pitch: float, roll: float, yaw: float, cam_h: float):
    """Track all 7 horizontal tapes across 0..76 cm straight drive to verify:
      1. Does odom distance match physical 20 cm tape spacing (odom scale)?
      2. Does camera calibration keep ALL 7 tapes stationary in odom world frame across 0..76 cm?"""
    d = np.load(OUT_DIR / f"{name}_drive.npz")
    kf_x, kf_y, kf_yaw, kf_pitch, kf_imgs = d["kf_x"], d["kf_y"], d["kf_yaw"], d["kf_pitch"], d["kf_imgs"]

    print(f"\n================ DYNAMIC 7-TAPE WORLD STABILITY: {name} ================")
    all_errs = []
    per_tape_xabs = {xt: [] for xt in TAPE_XS}
    for i in range(0, len(kf_x), 2):  # every 4 cm
        if kf_x[i] > 0.76:
            continue
        und = vision.undistort(kf_imgs[i])
        gray = cv2.cvtColor(und, cv2.COLOR_BGR2GRAY).astype(np.float32)
        ox, ou, ov, pt = detect_7_tapes_bottom_edges(gray, p_guess=pitch, r_guess=roll, y_guess=yaw, h_guess=cam_h, x_shift=float(kf_x[i]))
        if len(ox) == 0:
            continue
        for x_abs, (us, vs, *_) in pt.items():
            xb, yb = inv_ground_xy(us, vs, pitch, roll, yaw, cam_h)
            cp, sp = math.cos(kf_yaw[i]), math.sin(kf_yaw[i])
            Xw = kf_x[i] + cp * xb - sp * yb
            x_mean = float(Xw.mean())
            per_tape_xabs[x_abs].append((float(kf_x[i]), x_abs - float(kf_x[i]), x_mean, (x_mean - x_abs) * 1000.0))
            all_errs.append((x_mean - x_abs) * 1000.0)
    print(f"  Overall world-frame tape position RMS across 0..76 cm drive: {np.sqrt(np.mean(np.array(all_errs)**2)):.2f} mm (n={len(all_errs)} tape-frame obs)")
    for xt in TAPE_XS:
        rows = per_tape_xabs[xt]
        if not rows:
            continue
        xs_odom = np.array([r[0] for r in rows])
        xs_meas = np.array([r[2] for r in rows])
        errs = np.array([r[3] for r in rows])
        # Linear slope of measured Xw vs odom_x detects any odom scale error!
        sl = np.polyfit(xs_odom, xs_meas, 1)[0] if len(rows) >= 4 else 0.0
        print(f"    Tape {xt*100:5.1f}cm ({len(rows):2d} frames, x_rel={rows[-1][1]*100:4.0f}..{rows[0][1]*100:4.0f}cm): mean_Xw={xs_meas.mean()*100:6.2f}cm | err={errs.mean():+5.2f} ± {errs.std():4.2f} mm | dXw/dOdom={sl:+.4f}")


def main():
    # 1. Static 7-tape analysis on BOTH new runs!
    s_rest = analyze_static("rest10_213513")
    s_str = analyze_static("straight_212347")

    # 2. First solve wheel-motion MOUNT_YAW on BOTH runs (with nominal pitch=1.13, roll=-0.42, h=114.1)
    p0 = math.radians(1.13)
    r0 = math.radians(-0.42)
    h0 = vision.CAM_H
    yw_rest, alpha_rest, y0_rest, rms_rest, samp_rest = analyze_wheel_motion_yaw("rest10_213513", p0, r0, h0)
    yw_str, alpha_str, y0_str, rms_str, samp_str = analyze_wheel_motion_yaw("straight_212347", p0, r0, h0)

    # Joint wheel-motion MOUNT_YAW across BOTH runs simultaneously!
    def joint_yaw_res(params):
        mount_yaw, a1, d1, a2, d2 = params
        out = []
        for samps, a, d0 in ((samp_rest, a1, d1), (samp_str, a2, d2)):
            sa, ca = math.sin(a), math.cos(a)
            for _, Xi, Yi, Psi, us, vs in samps:
                xb, yb = inv_ground_xy(us, vs, p0, r0, mount_yaw, h0)
                cp, sp = math.cos(Psi), math.sin(Psi)
                Xw = Xi + cp * xb - sp * yb
                Yw = Yi + sp * xb + cp * yb
                out.append((-sa * Xw + ca * Yw - d0) * 1000.0)
        return np.concatenate(out)

    r_jy = least_squares(joint_yaw_res, [0.5*(yw_rest+yw_str), alpha_rest, y0_rest, alpha_str, y0_str])
    yw_joint = float(r_jy.x[0])
    print(f"\n>>> JOINT 2-RUN WHEEL-MOTION MOUNT_YAW = {math.degrees(yw_joint):+.4f} deg ({yw_joint:+.6f} rad) | RMS = {np.sqrt(np.mean(r_jy.fun**2)):.2f} mm <<<")
    print(f"    (rest10 placement alpha={math.degrees(r_jy.x[1]):+.3f} deg, y0={r_jy.x[2]*1000:+.1f} mm | straight placement alpha={math.degrees(r_jy.x[3]):+.3f} deg, y0={r_jy.x[4]*1000:+.1f} mm)")

    # 3. Now solve exact (total_pitch, roll, cam_h) on the 7 FULL-WIDTH static tapes (40..140 cm!)
    #    taking into account the exact robot placement (alpha, x_start_offset) for each run!
    #    Wait: check BOTH x_start_offset = 0 (exact axle on x=0) AND free x_start_offset,
    #    and check BOTH fixed cam_h=114.1mm AND free cam_h!
    print("\n================ 7-TAPE (40..140 cm) JOINT EXTRINSICS FIT ================")
    def eval_static_fit(tag, p, r, yw, h, alpha_1, alpha_2, dx1=0.0, dx2=0.0):
        print(f"\n[{tag}]")
        print(f"  total_pitch = {math.degrees(p):+.4f} deg | MOUNT_PITCH(vs REST 0.33) = {math.degrees(p)-0.33:+.4f} deg ({p-math.radians(0.33):+.6f} rad)")
        print(f"  roll        = {math.degrees(r):+.4f} deg ({r:+.6f} rad) | yaw = {math.degrees(yw):+.4f} deg ({yw:+.6f} rad) | cam_h = {h*1000:.2f} mm")
        for rname, (_, ox, ou, ov, pt, uc, vc), al, dx0 in (
            ("rest10_213513  ", s_rest, alpha_1, dx1),
            ("straight_212347", s_str, alpha_2, dx2),
        ):
            xb, yb = inv_ground_xy(ou, ov, p, r, yw, h)
            # Rotate into floor grid frame by -al (since floor x-axis is at +al in robot frame!)
            ca, sa = math.cos(al), math.sin(al)
            xg = ca * xb + sa * yb + dx0
            err = (xg - ox) * 1000.0
            print(f"  {rname} (alpha={math.degrees(al):+.2f}deg, dx0={dx0*1000:+.1f}mm): 40..140cm RMS = {np.sqrt(np.mean(err**2)):.2f} mm (max {np.max(np.abs(err)):.1f} mm)")
            parts = []
            for xm in TAPE_XS:
                m = np.isclose(ox, xm)
                if m.any():
                    parts.append(f"{int(xm*100)}:{err[m].mean():+.1f}±{err[m].std():.1f}")
            print("    " + " | ".join(parts))

    old_p = math.radians(0.33) + vision.MOUNT_PITCH
    eval_static_fit("0. BEFORE: calib_real_1205.yaml (using true placement alpha)", old_p, vision.MOUNT_ROLL, vision.MOUNT_YAW, vision.CAM_H, r_jy.x[1], r_jy.x[3])

    # Fit 1: Use wheel-verified MOUNT_YAW + exact placement alphas (a1, a2 from wheel motion!), fix cam_h = 114.1 mm, solve (pitch, roll)
    def res_7tapes(params, fix_h=None, use_alphas=(0.0, 0.0), fix_yaw=None):
        p, r = params[0], params[1]
        idx = 2
        if fix_yaw is None:
            yw = params[idx]; idx += 1
        else:
            yw = fix_yaw
        if fix_h is None:
            h = params[idx]; idx += 1
        else:
            h = fix_h
        res = []
        for (_, ox, ou, ov, _, _, _), al in zip((s_rest, s_str), use_alphas):
            xb, yb = inv_ground_xy(ou, ov, p, r, yw, h)
            ca, sa = math.cos(al), math.sin(al)
            xg = ca * xb + sa * yb
            # Weight far tapes equally in mm (40..140 cm!)
            res.append((xg - ox) * 1000.0)
        return np.concatenate(res)

    alphas_wheel = (float(r_jy.x[1]), float(r_jy.x[3]))
    f1 = least_squares(res_7tapes, [p0, r0], args=(vision.CAM_H, alphas_wheel, yw_joint))
    eval_static_fit("1. WHEEL-YAW + 7-tapes (40..140cm) [cam_h=114.1mm fixed]", f1.x[0], f1.x[1], yw_joint, vision.CAM_H, *alphas_wheel)

    f2 = least_squares(res_7tapes, [f1.x[0], f1.x[1], vision.CAM_H], args=(None, alphas_wheel, yw_joint),
                       bounds=([-0.15, -0.1, 0.100], [0.15, 0.1, 0.130]))
    eval_static_fit("2. WHEEL-YAW + 7-tapes (40..140cm) [pitch, roll, cam_h FREE]", f2.x[0], f2.x[1], yw_joint, f2.x[2], *alphas_wheel)

    # Also test rest10_213513 ALONE (since it had the clean 10s rest and near-zero placement error)
    def res_rest_only(params, fix_h=None):
        p, r = params[0], params[1]
        h = fix_h if fix_h is not None else params[2]
        _, ox, ou, ov, _, _, _ = s_rest
        xb, yb = inv_ground_xy(ou, ov, p, r, yw_joint, h)
        ca, sa = math.cos(alphas_wheel[0]), math.sin(alphas_wheel[0])
        return (ca * xb + sa * yb - ox) * 1000.0

    f3a = least_squares(res_rest_only, [f1.x[0], f1.x[1]], args=(vision.CAM_H,))
    f3b = least_squares(res_rest_only, [f3a.x[0], f3a.x[1], vision.CAM_H], args=(None,),
                        bounds=([-0.15, -0.1, 0.100], [0.15, 0.1, 0.130]))
    eval_static_fit("3a. rest10 ONLY (cam_h=114.1mm)", f3a.x[0], f3a.x[1], yw_joint, vision.CAM_H, *alphas_wheel)
    eval_static_fit("3b. rest10 ONLY (cam_h FREE)", f3b.x[0], f3b.x[1], yw_joint, f3b.x[2], *alphas_wheel)

    # 4. Re-iterate wheel-motion yaw once with exact solved (pitch, roll, cam_h) from Fit 2 to confirm convergence!
    p_fin, r_fin, h_fin = float(f2.x[0]), float(f2.x[1]), float(f2.x[2])
    yw_rest2, _, _, _, _ = analyze_wheel_motion_yaw("rest10_213513", p_fin, r_fin, h_fin)
    yw_str2, _, _, _, _ = analyze_wheel_motion_yaw("straight_212347", p_fin, r_fin, h_fin)
    print(f"\nRe-iterated MOUNT_YAW at final (p, r, h): rest10={math.degrees(yw_rest2):+.4f} deg, straight={math.degrees(yw_str2):+.4f} deg, mean={math.degrees(0.5*(yw_rest2+yw_str2)):+.4f} deg")

    # 5. Dynamic 7-tape world stability check across 0..76 cm straight drive!
    print("\n--- Dynamic check: BEFORE (calib_real_1205) vs AFTER (Fit 2) ---")
    analyze_dynamic_tapes("rest10_213513", old_p, vision.MOUNT_ROLL, vision.MOUNT_YAW, vision.CAM_H)
    analyze_dynamic_tapes("rest10_213513", p_fin, r_fin, yw_joint, h_fin)
    analyze_dynamic_tapes("straight_212347", p_fin, r_fin, yw_joint, h_fin)


if __name__ == "__main__":
    main()
