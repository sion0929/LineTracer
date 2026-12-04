#!/usr/bin/env python3
"""Re-measure the KS2/KS3 indicators through the runtime perception path.

The BEV is built with the branch's own vision module (LF_CAMERA_CALIB set to the candidate
yaml, LF_X_NEAR=0.350, LF_X_FAR=1.3, LF_Y_HALF=0.8), the camera pitch is the runtime value
(low-pass IMU body pitch + vision.MOUNT_PITCH, the same as node_core.pitch_at with
camera_pitch_source: lowpass), and the line mask is vision.line_mask_blackhat.

The KS3 raw-image detectors (seam rows, 50 % edge width, lateral seam spacing) are reused
through ks3_lib with the same camera model and the same runtime theta.
"""
import importlib
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import cv2
import yaml

ROOT = Path('.').resolve()
BASE = ROOT / 'experiments/real_calib_commit'
INC = BASE / 'in_calib'
CAL = ROOT / 'src/line_follower/config'
CACHE = INC / 'cache'
DENSE = INC / 'tmp_ks/dense_B2s'
TMP2 = INC / 'tmp_ks2'
OUT = BASE / 'tmp'
sys.path.insert(0, str(INC))
import ks3_lib as L  # noqa: E402

L.CACHE, L.DENSE, L.TMP2 = CACHE, DENSE, TMP2
L.TMP3 = OUT
CFG_BY_BAG = L.CFG_BY_BAG
GROUND_DEG = 1.0715
IMU_DT0 = 1.0 / 30.0


def load_runtime(cfg, tag, grid):
    p = OUT / f'calib_{tag}.yaml'
    cfg = {k: ([float(z) for z in v] if isinstance(v, (list, tuple)) else float(v))
           for k, v in cfg.items()}
    with open(p, 'w', encoding='utf-8') as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    os.environ['LF_CAMERA_CALIB'] = str(p)
    os.environ['LF_X_NEAR'] = '0.350'
    os.environ['LF_X_FAR'] = '1.3'
    os.environ['LF_Y_HALF'] = '0.8'
    import line_follower.vision as vision
    importlib.reload(vision)
    return vision


def pitch_series(bag):
    imu = np.load(TMP2 / bag / 'imu.npy')
    t = imu[:, 0]
    pr = np.radians(imu[:, 1])
    out = np.empty(len(t))
    pf = 0.0
    last = None
    for i in range(len(t)):
        dt = (t[i] - last) if last is not None else IMU_DT0
        if not 0.0 < dt < 0.2:
            dt = IMU_DT0
        pf += (1.0 - math.exp(-dt / 0.316)) * (pr[i] - pf)
        out[i] = pf
        last = t[i]
    return t, out


_PS = {}


def theta_of(v, bag, t_rel):
    if bag not in _PS:
        _PS[bag] = pitch_series(bag)
    t, pf = _PS[bag]
    return float(np.interp(t_rel, t, pf)) + v.MOUNT_PITCH


def y_cols(v, y_half=0.20):
    return int(round((v.Y_HALF - y_half) / v.RES)), int(round((v.Y_HALF + y_half) / v.RES))


def profile(v, gray, theta, y_half=0.20, pct=90, x_lo=0.40, x_hi=1.25):
    und = v.undistort(gray)
    bev, valid = v.bev_warp(und, theta, v.X_FAR)
    line, _ = v.line_mask_blackhat(und, theta=theta, x_max=v.X_FAR,
                                   kernel=9, min_diff=30.0, rel=0.25)
    seen = valid > 0
    bg = cv2.medianBlur(bev, 31).astype(np.float32)
    resp = np.clip(bg - bev.astype(np.float32), 0, None)
    keep = seen & ~(line > 0)
    c0, c1 = y_cols(v, y_half)
    rows = np.arange(int(round((v.X_FAR - x_hi) / v.RES)), int(round((v.X_FAR - x_lo) / v.RES)))
    sc = np.array([np.percentile(resp[r, c0:c1][keep[r, c0:c1]], pct)
                   if keep[r, c0:c1].sum() > 30 else np.nan for r in rows])
    ok = np.isfinite(sc)
    if ok.sum() > 2:
        sc = np.interp(rows, rows[ok], sc[ok])
    x = v.X_FAR - rows * v.RES
    o = np.argsort(x)
    return x[o], sc[o]


def peaks(x, s, thr=1.5, min_sep=0.08):
    out = []
    for i in range(1, len(s) - 1):
        if s[i] >= thr and s[i] >= s[i - 1] and s[i] >= s[i + 1]:
            out.append((float(s[i]), float(x[i])))
    out.sort(reverse=True)
    keep = []
    for val, xx in out:
        if all(abs(xx - z[1]) >= min_sep for z in keep):
            keep.append((val, xx))
    return np.array(sorted(z[1] for z in keep))


def grid_fit(xv, p_lo=0.15, p_hi=0.25, rms_max=0.004):
    if len(xv) < 3:
        return None
    best = None
    for P in np.arange(p_lo, p_hi + 1e-9, 0.0005):
        ang = 2 * np.pi * xv / P
        c, s = np.mean(np.cos(ang)), np.mean(np.sin(ang))
        if abs(c) + abs(s) < 1e-6:
            continue
        off = (math.atan2(s, c) / (2 * np.pi)) * P
        k = np.round((xv - off) / P)
        res = xv - (off + k * P)
        good = np.abs(res) < P / 4.0
        if good.sum() < 3:
            continue
        rms = float(np.sqrt(np.mean(res[good] ** 2)))
        score = rms + 0.002 * (len(xv) - good.sum())
        if best is None or score < best[0]:
            best = (score, float(P), rms, good)
    if best is None or best[2] > rms_max:
        return None
    P, rms, good = best[1], best[2], best[3]
    xm = np.sort(xv[good])
    return dict(P=P, rms=rms, x=xm)


def peaks_grid(x, s, frac=0.20, win=0.06):
    """Seam peaks for the grid fit: a local maximum over +-win metres, at least frac of the
    strongest response.  The weaker texture ripples between the 20 cm seams are dropped."""
    k = np.array([1, 2, 3, 2, 1], float)
    k /= k.sum()
    sm = np.convolve(s, k, 'same')
    cand = [(float(sm[i]), float(x[i])) for i in range(1, len(x) - 1)
            if sm[i] >= sm[i - 1] and sm[i] >= sm[i + 1]]
    keep = []
    for val, xx in sorted(cand, reverse=True):
        if val < max(1.5, frac * float(sm.max())):
            continue
        if all(abs(xx - z[1]) > win for z in keep):
            keep.append((val, xx))
    return np.array(sorted(z[1] for z in keep))


def t2_bev(v, frames, cond_runtime=True):
    Ps, ivs, nfit = [], [], 0
    for fr in frames:
        g = np.load(CACHE / f"{fr['name']}_gray.npy")
        bag = CFG_BY_BAG[fr['bag']]
        th = theta_of(v, bag, fr['t_rel']) if cond_runtime else v.MOUNT_PITCH
        x, s = profile(v, g, th)
        fit = grid_fit(peaks_grid(x, s))
        if fit is None:
            continue
        nfit += 1
        Ps.append(fit['P'])
        xm = fit['x']
        for a, b in zip(xm[:-1], xm[1:]):
            d = float(b - a)
            if 0.13 <= d <= 0.30:
                ivs.append((0.5 * (a + b), d))
    out = dict(n=nfit, P=float(np.median(Ps)) if Ps else None, bins={})
    for lo, hi in [(0.4, 0.6), (0.6, 0.8), (0.8, 1.0), (1.0, 1.2)]:
        vals = [d for m, d in ivs if lo <= m < hi]
        out['bins'][f'{lo}-{hi}'] = dict(n=len(vals),
                                         med=float(np.median(vals) * 100) if vals else None)
    return out


def t1_bev(v, cond_runtime=True):
    cache = json.load(open(DENSE / 'index.json'))
    odom = np.load(TMP2 / CFG_BY_BAG['B2'] / 'odom.npy')
    t = odom[:, 0]
    ds = np.r_[0, np.hypot(np.diff(odom[:, 1]), np.diff(odom[:, 2]))]
    ss = np.cumsum(ds)
    ts = np.array([f['t_rel'] for f in cache])
    S = np.interp(ts, t, ss) - np.interp(ts[0], t, ss)
    pk = []
    for fr in cache:
        g = np.load(DENSE / f"{fr['name']}_gray.npy")
        th = theta_of(v, CFG_BY_BAG['B2'], fr['t_rel']) if cond_runtime else v.MOUNT_PITCH
        x, s = profile(v, g, th)
        pk.append(peaks(x, s))
    dqs, spans = [], []
    for i0 in range(0, len(pk) - 8, 4):
        for p0 in pk[i0]:
            if not (0.75 <= p0 <= 1.20):
                continue
            tr = [(i0, p0)]
            for i in range(i0 + 1, len(pk)):
                pred = tr[-1][1] - (S[i] - S[i - 1])
                if len(pk[i]) == 0:
                    break
                j = int(np.argmin(np.abs(pk[i] - pred)))
                if abs(pk[i][j] - pred) > 0.07:
                    break
                tr.append((i, pk[i][j]))
            if len(tr) >= 8:
                xs = np.array([z[1] for z in tr])
                si = np.array([S[z[0]] for z in tr])
                if xs.max() - xs.min() < 0.40:
                    continue
                a = float(np.polyfit(xs, xs + si, 1)[0])
                dqs.append(a * (0.45 - 1.10) * 100.0)
                spans.append(xs.max() - xs.min())
    return dict(n=len(dqs), dq_cm=float(np.median(dqs)) if dqs else None,
                span_med=float(np.median(spans)) if spans else None)


def _fwhm(g, c0, c1):
    side = np.r_[g[max(0, c0 - 10):max(0, c0 - 1)], g[c1 + 2:c1 + 11]]
    if side.size < 4 or c1 - c0 < 1:
        return None
    level = 0.5 * (float(np.median(side)) + float(np.median(g[c0:c1])))

    def cross(a, b):
        for c in range(a, b):
            if (g[c] - level) * (g[c + 1] - level) <= 0 and g[c] != g[c + 1]:
                return c + (level - g[c]) / (g[c + 1] - g[c])
        return None

    left = cross(max(0, c0 - 3), c0 + 1)
    right = cross(c1 - 1, min(len(g) - 2, c1 + 3))
    if left is None or right is None or right <= left:
        return None
    return right - left


def width_ks2_bev(v, frames):
    per = []
    for fr in frames:
        g = np.load(CACHE / f"{fr['name']}_gray.npy")
        bag = CFG_BY_BAG[fr['bag']]
        th = theta_of(v, bag, fr['t_rel'])
        und = v.undistort(g)
        bev, valid = v.bev_warp(und, th, v.X_FAR)
        bg = cv2.medianBlur(bev, 31).astype(np.float32)
        dark = (((bev < bg - 30.0) & (bev < bg * 0.75) & (valid > 0))).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(dark, connectivity=8)
        if n <= 1:
            per.append([None] * 7)
            continue
        ci = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        comp = lab == ci
        bins = [[] for _ in range(7)]
        for row in np.flatnonzero(comp.any(axis=1)):
            cols = np.flatnonzero(comp[row])
            cuts = np.flatnonzero(np.diff(cols) > 1)
            runs = np.split(cols, cuts + 1)
            runs = [r for r in runs if 3 <= (r[-1] - r[0] + 1) <= 10]
            if not runs:
                continue
            rr = max(runs, key=len)
            c0, c1 = int(rr[0]), int(rr[-1]) + 1
            x = v.X_FAR - row * v.RES
            if not (0.40 <= x < 1.10):
                continue
            w = _fwhm(bev[row].astype(np.float32), c0, c1)
            if w is None:
                continue
            bins[min(6, int((x - 0.40) / 0.10))].append(w * v.RES * 100.0)
        per.append([float(np.median(b)) if b else None for b in bins])
    return [float(np.median([p[i] for p in per if p[i] is not None]))
            if any(p[i] is not None for p in per) else None for i in range(7)]


def width_ks3_raw(cam, frames):
    rows = []
    for fr in frames:
        th = theta_of_ks3(cam, fr)
        rows += L.width_rows_bevguide(cam, L.frame_gray(fr), th)
    bins = {}
    for b in range(7):
        vals = [r['width'] * 100 for r in rows if int((r['x'] - 0.40) / 0.10) == b]
        bins[f'{0.4 + 0.1 * b:.1f}'] = float(np.median(vals)) if vals else None
    return bins


def theta_of_ks3(cam, fr):
    bag = CFG_BY_BAG[fr['bag']]
    return L.theta_at(cam, bag, fr['t_rel'], True)


def lateral_ks3(cam, frames):
    lat = {}
    for fr in frames:
        r = L.lateral_seam_spacings(cam, L.frame_gray(fr), theta_of_ks3(cam, fr))
        for k, z in r['bins'].items():
            if z['med'] is not None:
                lat.setdefault(k, []).append(z['med'])
    return {k: float(np.median(v)) for k, v in lat.items()}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cache = json.load(open(CACHE / 'index.json'))
    c4 = yaml.safe_load(open(CAL / 'calib_real_1204.yaml', encoding='utf-8'))
    c5 = yaml.safe_load(open(CAL / 'calib_real_1205.yaml', encoding='utf-8'))
    res = {}
    for tag, cfg in [('A', c4), ('NEW', c5)]:
        v = load_runtime(cfg, tag, None)
        cam = L.Cam(cfg)
        _PS.clear()
        r = dict(tag=tag, fx=v.FX, cx=v.CX, cy=v.CY, cam_h=v.CAM_H, cam_x=v.CAM_X,
                 mount_pitch=v.MOUNT_PITCH, mount_deg=math.degrees(v.MOUNT_PITCH),
                 roll=v.MOUNT_ROLL, dist=list(v._DIST), x_near=v.X_NEAR, x_far=v.X_FAR)
        print('==', tag, 'pitch', round(r['mount_deg'], 4), 'fx', r['fx'], flush=True)
        r['T1'] = t1_bev(v)
        print(' T1', r['T1'], flush=True)
        r['T2_bev'] = t2_bev(v, cache)
        print(' T2bev', {k: (round(z['med'], 2) if z['med'] else None)
                         for k, z in r['T2_bev']['bins'].items()}, flush=True)
        r['width_ks2'] = width_ks2_bev(v, cache)
        print(' Wks2', [None if z is None else round(z, 2) for z in r['width_ks2']], flush=True)
        r['T2_raw'] = L.t2_spacings(cam, cache, True)
        print(' T2raw', {k: (round(z['med'], 2) if z['med'] else None)
                         for k, z in r['T2_raw']['bins'].items()}, flush=True)
        r['width_ks3'] = width_ks3_raw(cam, cache)
        print(' Wks3', {k: (None if z is None else round(z, 2))
                        for k, z in r['width_ks3'].items()}, flush=True)
        r['lateral'] = lateral_ks3(cam, cache)
        print(' lateral', {k: round(z, 2) for k, z in r['lateral'].items()}, flush=True)
        res[tag] = r
    (OUT / 'runtime_results.json').write_text(json.dumps(res, indent=1, default=float))
    print('wrote', OUT / 'runtime_results.json')


if __name__ == '__main__':
    main()
