"""Output path shaping (phase 5, planning team): straight runs on one line, 90-degree corners as a vertex.

Why: control/rule.py sets the speed from the heading change between >= 5 cm chords of the path, so a
lateral wobble of 1-2 mm already reads as kappa ~1 1/m (v_c = sqrt(a_lat / kappa) = 0.22 m/s at a_lat
0.05). Real bags 12-05: on straights with no corner in braking reach a path kink was the binding speed
limit in 42-64 % of frames at v_max 0.25 (planning/SHAPE.md 1). The kinks come from the lock / snap
seam chain (~55 %), the map's own line centre (~35 %) and trace (~5 %).

What: split the path with Douglas-Peucker, merge pieces that fit one line, keep runs that are long and
thin enough to be painted straights (loop r 0.1 m and teardrop arcs fail the length / residual test),
project their points on the total-least-squares line. Optionally two straights meeting at 90 deg
+- VERTEX_TOL over a short rounded stretch become the two lines through their intersection (the
corner vertex), remembered while the robot drives up to it.

Output only: JudgePlanner keeps its raw path for every decision (lock, snap, trace, prune, finish) and
hands this shaped copy to control (judge.py _shape_*). Pure functions on (x, y) odom points ~2 cm apart.
"""
import math

import numpy as np


def _dp(P, eps):
    """Douglas-Peucker breakpoints (sorted indices, first and last included)."""
    n = len(P)
    keep = np.zeros(n, bool)
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        d = P[b] - P[a]
        L = math.hypot(d[0], d[1])
        q = P[a + 1:b] - P[a]
        if L < 1e-9:
            dist = np.hypot(q[:, 0], q[:, 1])
        else:
            dist = np.abs(q[:, 0] * d[1] - q[:, 1] * d[0]) / L
        k = int(np.argmax(dist))
        if dist[k] > eps:
            m = a + 1 + k
            keep[m] = True
            stack.append((a, m))
            stack.append((m, b))
    return [int(i) for i in np.nonzero(keep)[0]]


def _tls(Q):
    """centroid, unit direction (first -> last), signed perpendicular residuals."""
    c = Q.mean(axis=0)
    X = Q - c
    sxx, syy, sxy = float((X[:, 0] ** 2).sum()), float((X[:, 1] ** 2).sum()), float((X[:, 0] * X[:, 1]).sum())
    th = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    d = np.array([math.cos(th), math.sin(th)])
    if float(np.dot(Q[-1] - Q[0], d)) < 0.0:
        d = -d
    return c, d, X @ np.array([-d[1], d[0]])


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _fits(Q, tol, tol_mean):
    c, d, r = _tls(Q)
    ar = np.abs(r)
    return (float(ar.max()) <= tol and float(ar.mean()) <= tol_mean), c, d


def _fill(a, b, step):
    """points strictly between a and b every ~step (none when closer than 1.5 step)."""
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    m = int(L / step + 0.5)
    if m < 2:
        return []
    return [(a[0] + (b[0] - a[0]) * k / m, a[1] + (b[1] - a[1]) * k / m) for k in range(1, m)]


def _intersect(c1, d1, c2, d2):
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-6:
        return None
    w = c2 - c1
    t1 = (w[0] * d2[1] - w[1] * d2[0]) / den
    return c1 + t1 * d1


def straight_runs(P, cfg):
    """Accepted straight runs [(a, b, c, d)] (inclusive indices, TLS centroid / direction)."""
    n = len(P)
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    bk = _dp(P, cfg['eps'])
    pieces = list(zip(bk, bk[1:]))
    merged = []
    for a, b in pieces:
        if merged:
            a0, b0 = merged[-1]
            ok, _, _ = _fits(P[a0:b + 1], cfg['tol'], cfg['tol_mean'])
            if ok:
                merged[-1] = (a0, b)
                continue
        merged.append((a, b))
    runs = []
    for a, b in merged:
        if b - a + 1 < 5 or s[b] - s[a] < cfg['min_len']:
            continue
        ok, c, d = _fits(P[a:b + 1], cfg['tol'], cfg['tol_mean'])
        if ok:
            runs.append([a, b, c, d])
    # optional jog merge: two near-parallel straights joined by a short step (a line drawn twice a cm
    # or two apart) -> one line through both, if every point stays within cfg['jog'] of it
    if cfg['jog'] > 0.0 and len(runs) >= 2:
        out = [runs[0]]
        for r in runs[1:]:
            p = out[-1]
            ang = abs(_wrap(math.atan2(r[3][1], r[3][0]) - math.atan2(p[3][1], p[3][0])))
            if ang <= math.radians(4.0) and s[r[0]] - s[p[1]] <= 0.06:
                c, d, res = _tls(P[p[0]:r[1] + 1])
                if float(np.abs(res).max()) <= cfg['jog']:
                    out[-1] = [p[0], r[1], c, d]
                    continue
            out.append(r)
        runs = out
    # path head: the first points before the first straight (lock / snap seam hooks near the axle, the
    # kinks that cap the speed most because no braking distance is left) join it when they stay within
    # cfg['head'] of its line and run along it
    if cfg.get('head', 0.0) > 0.0 and runs and 0 < runs[0][0] and s[runs[0][0]] <= 0.12:
        a, b, c, d = runs[0]
        nrm = np.array([-d[1], d[0]])
        q = P[:a] - c
        lat = np.abs(q @ nrm)
        lon = np.r_[q @ d, float(np.dot(P[a] - c, d))]
        if float(lat.max()) <= cfg['head'] and bool(np.all(np.diff(lon) > -0.005)):
            runs[0] = [0, b, c, d]
    # curve guard: straights chained at 8-60 deg with (almost) nothing between are chords of an arc,
    # not painted straights -> leave that stretch as traced
    bad = set()
    for i in range(len(runs) - 1):
        p, r = runs[i], runs[i + 1]
        ang = abs(_wrap(math.atan2(r[3][1], r[3][0]) - math.atan2(p[3][1], p[3][0])))
        if r[0] - p[1] <= 1 and math.radians(8.0) <= ang <= math.radians(60.0):
            bad.update((i, i + 1))
    return [tuple(r) for i, r in enumerate(runs) if i not in bad], s


def _vertex_between(P, s, r1, r2, cfg):
    """Vertex for straights r1 -> r2 meeting at 90 +- tol over a short bend, else None."""
    a1, b1, c1, d1 = r1
    a2, b2, c2, d2 = r2
    if s[a2] - s[b1] > cfg['vgap']:
        return None
    th = math.atan2(d1[0] * d2[1] - d1[1] * d2[0], float(np.dot(d1, d2)))
    if abs(abs(th) - 0.5 * math.pi) > cfg['vtol']:
        return None
    # the traced bend turns the same way and about as much (a loop turns ~270-360 deg)
    i0, i1 = max(a1, b1 - 2), min(b2, a2 + 2)
    hs = [math.atan2(P[k + 1][1] - P[k][1], P[k + 1][0] - P[k][0]) for k in range(i0, i1)]
    turn = sum(_wrap(h2 - h1) for h1, h2 in zip(hs, hs[1:]))
    if abs(turn - th) > math.radians(35.0):
        return None
    V = _intersect(c1, d1, c2, d2)
    if V is None:
        return None
    if not (-0.03 <= float(np.dot(V - P[b1], d1)) <= cfg['vreach']):
        return None
    if not (-0.03 <= float(np.dot(P[a2] - V, d2)) <= cfg['vreach']):
        return None
    if float(np.min(np.hypot(*(P[b1:a2 + 1] - V).T))) > 0.05:
        return None
    if not _inside_corner(P[max(a1, b1 - 1):min(b2, a2 + 1) + 1], V, d1, d2):
        return None
    return V, th


def _inside_corner(Q, V, d1, d2, tol=0.01):
    """A traced corner rounds inside its vertex: every point lies on the turn side of both legs (within
    tol). A bend that bulges outside (V3_06 31.5 s, 2nd corner: the first leg fitted on a drifting
    approach put the vertex 3 cm inside the traced path) is not a corner to sharpen."""
    if len(Q) == 0:
        return True
    sg = 1.0 if d1[0] * d2[1] - d1[1] * d2[0] >= 0.0 else -1.0
    n1 = sg * np.array([-d1[1], d1[0]])
    n2 = sg * np.array([-d2[1], d2[0]])
    q = np.asarray(Q, float) - V
    return bool(np.all(q @ n1 >= -tol) and np.all(q @ n2 >= -tol))


def shape_path(pts, cfg, pose=None, mem=None):
    """Shaped copy of pts and the vertex memory for the next call.

    cfg keys: straight, vertex (bools), eps, min_len, tol, tol_mean, jog, vtol [rad], vgap, vreach, step.
    mem: None or dict(V, d1, d2) of the last vertex, kept while the robot has not reached it."""
    P = np.asarray(pts, float).reshape(-1, 2)
    n = len(P)
    if n < 5:
        return [tuple(map(float, q)) for q in pts], None
    runs, s = straight_runs(P, cfg)
    runs = list(runs)
    Q = P.copy()
    if cfg['straight']:
        for a, b, c, d in runs:
            Q[a:b + 1] = c + np.outer((P[a:b + 1] - c) @ d, d)
    if not cfg['vertex']:
        return _dedupe(Q, []), None
    # vertices between consecutive straights
    verts = []
    for i in range(len(runs) - 1):
        v = _vertex_between(P, s, runs[i], runs[i + 1], cfg)
        if v is not None:
            verts.append((i, v[0]))
    new_mem = None
    if verts:
        i, V = verts[0]
        w = min(s[runs[i][1]] - s[runs[i][0]], s[runs[i + 1][1]] - s[runs[i + 1][0]])
        if mem is not None and float(np.hypot(*(V - mem['V']))) <= 0.03:
            # the same corner seen again: average the vertex, weighted by the shorter leg (a leg cut
            # short near the robot or at the view edge tilts the fitted line and moves its vertex)
            W = mem.get('w', 0.0) + w
            V = (mem['V'] * mem.get('w', 0.0) + V * w) / W
            verts[0] = (i, V)
        else:
            W = w
        new_mem = dict(V=V, d1=runs[i][3], d2=runs[i + 1][3], w=W)
    elif mem is not None and pose is not None:
        # robot close to the remembered vertex: the straight before it is too short to fit now
        V, d1, d2 = mem['V'], mem['d1'], mem['d2']
        if float(np.dot(np.asarray(pose[:2]) - V, d1)) < -0.005 \
                and float(np.min(np.hypot(*(P - V).T))) <= 0.05:
            for j, r in enumerate(runs):
                ang = abs(_wrap(math.atan2(r[3][1], r[3][0]) - math.atan2(d2[1], d2[0])))
                off = abs(float(np.dot(V - r[2], np.array([-r[3][1], r[3][0]]))))
                if ang <= math.radians(10.0) and off <= 0.02 and float(np.dot(P[r[0]] - V, d2)) >= -0.03:
                    V2 = _intersect(V, d1, r[2], r[3])
                    if V2 is not None and float(np.hypot(*(V2 - V))) <= 0.02 \
                            and _inside_corner(P[np.hypot(*(P - V).T) <= 0.08], V, d1, r[3], 0.012):
                        # keep the remembered vertex fixed (no drift); both legs drawn through it
                        head = [k for k in range(0, r[0]) if float(np.dot(P[k] - V, d1)) < -0.005]
                        h0, h1 = (head[0], head[-1]) if head else (0, 0)
                        runs = [(h0, h1, V, d1), (r[0], r[1], V, r[3])] + list(runs[j + 1:])
                        verts = [(0, V)]
                        new_mem = dict(mem)
                    break
    if not verts:
        return _dedupe(Q, []), new_mem
    # every vertex: both legs drawn through it exactly (V one point, the legs' points collinear with it)
    for i, V in verts:
        runs[i] = (runs[i][0], runs[i][1], V, runs[i][3])
        runs[i + 1] = (runs[i + 1][0], runs[i + 1][1], V, runs[i + 1][3])
    # assemble: points outside the corners as above, the two legs of a corner cut at its vertex
    step = cfg['step']
    after = {i: V for i, V in verts}
    out = [tuple(q) for q in Q[:runs[0][0]]]
    for i, (a, b, c, d) in enumerate(runs):
        corner = (i in after) or (i - 1 in after)
        if corner or cfg['straight']:
            leg = [c + float(np.dot(P[k] - c, d)) * d for k in range(a, b + 1)]
        else:
            leg = [Q[k] for k in range(a, b + 1)]
        if i - 1 in after:
            V = after[i - 1]
            leg = [q for q in leg if float(np.dot(q - V, d)) > 0.5 * step]
        if i in after:
            V = after[i]
            leg = [q for q in leg if float(np.dot(q - V, d)) < -0.5 * step]
        if i - 1 in after and leg:
            out.extend(_fill(out[-1], leg[0], step))
        out.extend(tuple(q) for q in leg)
        if i in after:
            V = after[i]
            if out:
                out.extend(_fill(out[-1], V, step))
            out.append((float(V[0]), float(V[1])))
        else:
            nxt = runs[i + 1][0] if i + 1 < len(runs) else n
            out.extend(tuple(q) for q in Q[b + 1:nxt])
    return _dedupe(out, [V for _, V in verts]), new_mem


def _dedupe(out, keep, dmin=0.01):
    """Drop points closer than dmin to the previous kept one (never a vertex): no duplicate points and
    no piece shorter than 1 cm next to a vertex (control reads the corner as straight + V + straight)."""
    res = []
    kv = [(float(V[0]), float(V[1])) for V in keep]
    for q in out:
        q = (float(q[0]), float(q[1]))
        isv = any(abs(q[0] - v[0]) < 1e-12 and abs(q[1] - v[1]) < 1e-12 for v in kv)
        if res and math.hypot(q[0] - res[-1][0], q[1] - res[-1][1]) < dmin:
            if isv:
                res[-1] = q            # the vertex wins over the point just before it
            continue
        res.append(q)
    return res
