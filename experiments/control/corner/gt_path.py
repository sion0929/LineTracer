#!/usr/bin/env python3
"""Reference line ("정답 경로") of a run from its own bag: the /lf/map line cells -> skeleton -> the route the
robot drove, as an ordered 1 cm polyline in the odom frame.

The map is the one perception built from the same odometry, so the polyline and /odom share one frame.
Dijkstra on the skeleton pixels, with a cost that grows with the distance to the driven trajectory, picks
the driven route through crossings and side branches and follows the line into each corner vertex (the
trajectory itself cuts the corners). Gaps in the skeleton (erased line) are bridged along the trajectory
at a high cost. Evaluation only (rule R1: never used by the robot).

  python3 experiments/control/corner/gt_path.py RUN.pkl OUT.npz [--png OUT.png]
"""
import argparse
import math
import pickle

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra


def global_map(run, X0=-2.1, Y0=-2.1, W=700, H=700):
    maps = run['maps']
    res = maps[0][1]
    line = np.zeros((H, W), np.int32)
    free = np.zeros((H, W), np.int32)
    for _, _, w, h, ox, oy, g in maps:
        ix, iy = int(round((ox - X0) / res)), int(round((oy - Y0) / res))
        line[iy:iy + h, ix:ix + w] += (g == 100)
        free[iy:iy + h, ix:ix + w] += (g == 0)
    return line, free, (X0, Y0, res)


def driven(run):
    o = run['odom']
    xy = o[:, 2:4]
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    return xy, s


def extract(run, sigma=0.04, gap_cost=25.0):
    line, free, (X0, Y0, res) = global_map(run)
    p = line / np.maximum(1, line + free)
    mask = ((p >= 0.35) & (line >= 2)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    skel = cv2.ximgproc.thinning(mask) > 0
    xy, s = driven(run)
    # trajectory raster (dense, 5 mm) -> distance of every cell to it
    q = np.arange(0.0, s[-1], 0.005)
    tx, ty = np.interp(q, s, xy[:, 0]), np.interp(q, s, xy[:, 1])
    ti = np.clip(np.round((ty - Y0) / res).astype(int), 0, line.shape[0] - 1)
    tj = np.clip(np.round((tx - X0) / res).astype(int), 0, line.shape[1] - 1)
    traj = np.zeros_like(skel)
    traj[ti, tj] = True
    dtraj = distance_transform_edt(~traj) * res
    near = dtraj < 0.15
    nodes = (skel & near) | traj
    idx = -np.ones(skel.shape, np.int64)
    ii, jj = np.nonzero(nodes)
    idx[ii, jj] = np.arange(len(ii))
    rows, cols, wts = [], [], []
    H, W = skel.shape
    for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a_i, a_j = ii, jj
        b_i, b_j = ii + di, jj + dj
        ok = (b_i >= 0) & (b_i < H) & (b_j >= 0) & (b_j < W)
        a_i, a_j, b_i, b_j = a_i[ok], a_j[ok], b_i[ok], b_j[ok]
        ok = idx[b_i, b_j] >= 0
        a_i, a_j, b_i, b_j = a_i[ok], a_j[ok], b_i[ok], b_j[ok]
        L = math.hypot(di, dj) * res
        both_skel = skel[a_i, a_j] & skel[b_i, b_j]
        dm = 0.5 * (dtraj[a_i, a_j] + dtraj[b_i, b_j])
        wt = np.where(both_skel, L * (1.0 + (dm / sigma) ** 2), L * gap_cost)
        rows += [idx[a_i, a_j]]
        cols += [idx[b_i, b_j]]
        wts += [wt]
    # skeleton <-> trajectory links (bridges over gaps): each trajectory cell to skeleton cells within 4 cm
    sk_i, sk_j = np.nonzero(skel & near)
    if len(sk_i):
        from scipy.spatial import cKDTree
        tree = cKDTree(np.c_[sk_i, sk_j])
        tr_i, tr_j = np.nonzero(traj & ~skel)
        pairs = tree.query_ball_point(np.c_[tr_i, tr_j], r=0.04 / res)
        for k, lst in enumerate(pairs):
            for m in lst:
                d = math.hypot(tr_i[k] - sk_i[m], tr_j[k] - sk_j[m]) * res
                rows.append(np.array([idx[tr_i[k], tr_j[k]]]))
                cols.append(np.array([idx[sk_i[m], sk_j[m]]]))
                wts.append(np.array([d * gap_cost + 0.02]))
    r = np.concatenate(rows); c = np.concatenate(cols); w = np.concatenate(wts)
    G = coo_matrix((np.r_[w, w], (np.r_[r, c], np.r_[c, r])), shape=(len(ii), len(ii))).tocsr()
    # waypoints on the skeleton every ~0.6 m of the driven trajectory (on straight stretches), routed
    # one after the other: a single start -> end search took the crossing as a shortcut past the loop
    sk_xy = np.c_[sk_j * res + X0, sk_i * res + Y0]
    hd = np.unwrap(np.arctan2(np.gradient(np.interp(q, s, xy[:, 1])), np.gradient(np.interp(q, s, xy[:, 0]))))

    def straight_at(sq):
        k0, k1 = np.searchsorted(q, [sq - 0.12, sq + 0.12])
        k1 = min(k1, len(hd) - 1)
        return abs(hd[k1] - hd[max(0, k0)]) < math.radians(8)

    def nearest_skel(x, y):
        d = (sk_xy[:, 0] - x) ** 2 + (sk_xy[:, 1] - y) ** 2
        m = int(np.argmin(d))
        return idx[sk_i[m], sk_j[m]], math.sqrt(d[m])

    wps = []
    sq = 0.15
    while sq < s[-1] - 0.15:
        for off in np.arange(0.0, 0.5, 0.02):
            if straight_at(sq + off):
                sq += off
                break
        n, d = nearest_skel(np.interp(sq, s, xy[:, 0]), np.interp(sq, s, xy[:, 1]))
        if d < 0.06:
            wps.append((sq, n))
        sq += 0.6
    end_n, _ = nearest_skel(np.interp(s[-1] - 0.15, s, xy[:, 0]), np.interp(s[-1] - 0.15, s, xy[:, 1]))
    if wps[-1][1] != end_n:
        wps.append((s[-1] - 0.15, end_n))
    # graph restricted to cells near the trajectory between consecutive waypoints
    G = G.tocoo()
    node_q = np.full(len(ii), -1.0)                 # arc position of the nearest trajectory sample
    from scipy.spatial import cKDTree
    tq = cKDTree(np.c_[tx, ty])
    dd, kk = tq.query(np.c_[jj * res + X0, ii * res + Y0], k=12)
    seq = [wps[0][1]]
    for (sa, na), (sb, nb) in zip(wps[:-1], wps[1:]):
        lo, hi = sa - 0.25, sb + 0.25
        okn = ((q[kk] >= lo) & (q[kk] <= hi) & (dd < 0.15)).any(axis=1)
        e = okn[G.row] & okn[G.col]
        Gs = coo_matrix((G.data[e], (G.row[e], G.col[e])), shape=G.shape).tocsr()
        _, pred = dijkstra(Gs, indices=na, return_predecessors=True)
        part = [nb]
        while part[-1] != na and pred[part[-1]] >= 0:
            part.append(pred[part[-1]])
        if part[-1] != na:
            part = [nb, na]                         # unreachable: straight jump
        seq += part[::-1][1:]
    P = np.c_[jj[seq] * res + X0, ii[seq] * res + Y0]
    on_skel = skel[ii[seq], jj[seq]]
    # light smoothing (5 cm window) keeps 90 deg vertices sharp to ~2 cm
    P = smooth(P, 5)
    # extend both ends along the local direction to cover the driven start / end
    P = extend_ends(P, xy)
    return resample(P, 0.01), dict(skel=skel, mask=mask, origin=(X0, Y0, res), on_skel=float(on_skel.mean()))


def smooth(P, k):
    if len(P) < 2 * k:
        return P
    ker = np.ones(k) / k
    out = P.copy()
    for d in range(2):
        pad = np.r_[np.full(k, P[0, d]), P[:, d], np.full(k, P[-1, d])]
        out[:, d] = np.convolve(pad, ker, 'same')[k:-k]
    return out


def resample(P, step):
    d = np.hypot(*np.diff(P, axis=0).T)
    keep = np.r_[True, d > 1e-6]
    P = P[keep]
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    q = np.arange(0.0, s[-1], step)
    return np.c_[np.interp(q, s, P[:, 0]), np.interp(q, s, P[:, 1])]


def extend_ends(P, xy):
    def ext(A, B, target):
        u = (A - B) / max(1e-9, np.hypot(*(A - B)))
        L = float(np.dot(target - A, u))
        if L <= 0.0:
            return np.empty((0, 2))
        n = int(L / 0.01) + 1
        return A + np.outer(np.linspace(L, 0.01, n), u)
    head = ext(P[0], P[min(8, len(P) - 1)], xy[0])
    tail = ext(P[-1], P[max(-9, -len(P))], xy[-1])[::-1]
    return np.r_[head, P, tail]


def lateral(P, pts):
    """Signed distance of pts to the polyline P (+ = left of the line direction) and arc position s."""
    from scipy.spatial import cKDTree
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    tree = cKDTree(P)
    _, k = tree.query(pts)
    k = np.clip(k, 0, len(P) - 2)
    out_d, out_s = np.empty(len(pts)), np.empty(len(pts))
    for n, (pt, i) in enumerate(zip(pts, k)):
        best = None
        for j in (i - 1, i, i + 1):
            if j < 0 or j >= len(P) - 1:
                continue
            a, b = P[j], P[j + 1]
            u = b - a
            L2 = float(u @ u)
            tt = min(1.0, max(0.0, float((pt - a) @ u) / L2))
            f = a + tt * u
            d = math.hypot(*(pt - f))
            if best is None or d < best[0]:
                sign = 1.0 if (u[0] * (pt[1] - a[1]) - u[1] * (pt[0] - a[0])) >= 0 else -1.0
                best = (d, sign * d, s[j] + tt * math.sqrt(L2))
        out_d[n], out_s[n] = best[1], best[2]
    return out_d, out_s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('out')
    ap.add_argument('--png')
    a = ap.parse_args()
    run = pickle.load(open(a.run, 'rb'))
    P, info = extract(run)
    np.savez(a.out, gt=P)
    xy, s = driven(run)
    lat, _ = lateral(P, xy[::5])
    print(f'gt length {len(P) * 0.01:.2f} m, driven {s[-1]:.2f} m, on skeleton {info["on_skel"] * 100:.0f} %, '
          f'driven |lat| mean {np.abs(lat).mean() * 100:.2f} cm, p95 {np.percentile(np.abs(lat), 95) * 100:.2f} cm')
    if a.png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        X0, Y0, res = info['origin']
        sk = info['skel']
        fig, ax = plt.subplots(figsize=(11, 10))
        ext = [X0, X0 + sk.shape[1] * res, Y0, Y0 + sk.shape[0] * res]
        ax.imshow(info['mask'] > 0, origin='lower', extent=ext, cmap='Greys', alpha=0.35)
        ax.plot(xy[:, 0], xy[:, 1], 'r-', lw=0.7, label='driven (odom)')
        ax.plot(P[:, 0], P[:, 1], 'b-', lw=1.0, label='reference line')
        ax.set_xlim(xy[:, 0].min() - 0.2, xy[:, 0].max() + 0.2)
        ax.set_ylim(xy[:, 1].min() - 0.2, xy[:, 1].max() + 0.2)
        ax.set_aspect('equal'); ax.legend(); ax.grid(alpha=0.3)
        plt.savefig(a.png, dpi=90, bbox_inches='tight')


if __name__ == '__main__':
    main()
