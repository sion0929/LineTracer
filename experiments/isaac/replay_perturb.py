"""Replay perturbations: failure-like motion for perception logs (stdlib only).

Mode strings (ISAAC_REPLAY_MODE or --replay-mode), default "none":
  offset:<cm>      parallel to the route at a lateral offset (+ = left, - = right), 0.3 m blends
  overshoot:<cm>   at corners sharper than 60 deg, drive on straight 10-20 cm (default 15), stop,
                   turn in place toward the route, rejoin it over 0.3 m
  decoy:<k>|all    enter the k-th (1-based, in route order) dead-end decoy, turn 180 deg at its
                   end, come back, continue; no decoy -> same as none
  spin:<s>         stop at route arc s [m] and turn 360 deg in place; spin:every<N> every N m

The trajectory is built once as one pose per simulation tick (x, y, yaw, route progress s,
off-route distance). Moving samples are at most speed/HZ apart, in-place turns run at 1 rad/s.
"""

import math
from bisect import bisect_right

BLEND = 0.3             # offset blend in/out
REJOIN = 0.5            # overshoot rejoin length (gentler: < 1.5 rad/s at 0.2 m/s)
TURN_RATE = 1.0          # rad/s for every in-place turn
HOLD_S = 0.3             # standstill before and after each in-place turn
CORNER_DEG = 60.0
CORNER_WINDOW = 0.15
OVERSHOOT_DEFAULT_CM = 15.0
DECOY_STOP = 0.05        # stop this far before the decoy end
STEP = 0.005             # resolution of generated curves [m]


def smoothstep(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3 - 2 * t)


def parse_spec(text):
    """Return (kind, params). Raises ValueError for anything malformed."""
    text = (text or "none").strip()
    kind, _, arg = text.partition(":")
    kind, arg = kind.lower(), arg.strip()
    if kind == "none" and not arg:
        return "none", {}
    try:
        if kind == "offset":
            cm = float(arg)
            if not math.isfinite(cm):
                raise ValueError
            return "offset", {"cm": cm}
        if kind == "overshoot":
            cm = float(arg) if arg else OVERSHOOT_DEFAULT_CM
            if not (math.isfinite(cm) and cm > 0):
                raise ValueError
            return "overshoot", {"cm": cm}
        if kind == "decoy":
            k = 0 if arg.lower() == "all" else int(arg or 1)
            if k < 0 or (arg.lower() != "all" and k < 1):
                raise ValueError
            return "decoy", {"k": k}
        if kind == "spin":
            if arg.lower().startswith("every"):
                every = float(arg[5:])
                if not (math.isfinite(every) and every > 0):
                    raise ValueError
                return "spin", {"every": every}
            s = float(arg)
            if not (math.isfinite(s) and s >= 0):
                raise ValueError
            return "spin", {"s": s}
    except ValueError:
        pass
    raise ValueError(f"Invalid replay mode {text!r}; use none, offset:<cm>, overshoot:<cm>, "
                     "decoy:<k>, spin:<s> or spin:every<N>")


class Route:
    """Ordered polyline sampled by arc length exactly like drive_core.Replay."""

    def __init__(self, segments, arc):
        self.segments = segments
        self.arc = list(arc)
        self.S = self.arc[-1]
        last = segments[-1]
        self.pts = [(s[0], s[1]) for s in segments] + [(last[0] + last[2], last[1] + last[3])]

    def at(self, s):
        s = max(0.0, min(self.S, s))
        i = min(bisect_right(self.arc, s) - 1, len(self.segments) - 1)
        ax, ay, dx, dy, _, ds = self.segments[i]
        f = (s - self.arc[i]) / ds
        return ax + f * dx, ay + f * dy, math.atan2(dy, dx)

    def yaw(self, s):
        return self.at(s)[2]

    def slice(self, s0, s1):
        """Points (x, y, s) along the route from s0 to s1 including interior vertices."""
        x, y, _ = self.at(s0)
        pts = [(x, y, s0)]
        i = bisect_right(self.arc, s0)
        while i < len(self.arc) and self.arc[i] < s1:
            pts.append((*self.pts[i], self.arc[i]))
            i += 1
        x, y, _ = self.at(s1)
        pts.append((x, y, s1))
        return pts

    def nearest(self, x, y):
        best = (math.inf, 0.0, 0.0, 0.0)
        for i, (ax, ay, dx, dy, norm2, ds) in enumerate(self.segments):
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / norm2))
            px, py = ax + t * dx, ay + t * dy
            d = math.hypot(x - px, y - py)
            if d < best[0]:
                best = (d, self.arc[i] + t * ds, px, py)
        return best  # distance, arc, x, y


class Builder:
    def __init__(self, route, speed, hz):
        self.route, self.hz = route, hz
        self.ds = speed / hz
        self.samples = []        # (x, y, yaw, s, dev)
        self.tags = []
        self.spans = {}
        x, y, yaw = route.at(0.0)
        self.emit(x, y, yaw, 0.0, None)

    def emit(self, x, y, yaw, s, tag):
        rx, ry, _ = self.route.at(s)
        self.samples.append((x, y, math.remainder(yaw, math.tau), s, math.hypot(x - rx, y - ry)))
        self.tags.append(tag)
        if tag is not None:
            span = self.spans.setdefault(tag, [len(self.samples) - 1, len(self.samples) - 1])
            span[1] = len(self.samples) - 1

    def path(self, pts, tag=None):
        """Drive the polyline (x, y, s) at constant speed; yaw follows each segment."""
        x0, y0, _, s0, _ = self.samples[-1]
        pts = [(x0, y0, s0)] + [p for p in pts]
        cum, segs = [0.0], []
        for a, b in zip(pts, pts[1:]):
            length = math.hypot(b[0] - a[0], b[1] - a[1])
            cum.append(cum[-1] + length)
            segs.append(math.atan2(b[1] - a[1], b[0] - a[0]) if length > 1e-12 else None)
        total = cum[-1]
        if total < 1e-9:
            return
        n = max(1, math.ceil(total / self.ds - 1e-9))
        yaw = self.samples[-1][2]
        for k in range(1, n + 1):
            d = total * k / n
            j = min(bisect_right(cum, d) - 1, len(segs) - 1)
            while j > 0 and segs[j] is None:
                j -= 1
            seg = cum[j + 1] - cum[j]
            f = (d - cum[j]) / seg if seg > 1e-12 else 1.0
            a, b = pts[j], pts[j + 1]
            if segs[j] is not None:
                yaw = segs[j]
            self.emit(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw,
                      a[2] + f * (b[2] - a[2]), tag)

    def route_to(self, s0, s1, tag=None):
        if s1 > s0 + 1e-9:
            self.path(self.route.slice(s0, s1), tag)

    def hold(self, tag=None, seconds=HOLD_S):
        x, y, yaw, s, _ = self.samples[-1]
        for _ in range(max(1, round(seconds * self.hz))):
            self.emit(x, y, yaw, s, tag)

    def turn(self, dyaw, tag=None, rate=TURN_RATE):
        x, y, yaw, s, _ = self.samples[-1]
        n = max(1, math.ceil(abs(dyaw) / (rate / self.hz) - 1e-9))
        for k in range(1, n + 1):
            self.emit(x, y, yaw + dyaw * k / n, s, tag)

    def turn_to(self, yaw, tag=None):
        self.turn(math.remainder(yaw - self.samples[-1][2], math.tau), tag)

    def stop_turn(self, dyaw=None, to=None, tag=None):
        self.hold(tag)
        if to is not None:
            self.turn_to(to, tag)
        else:
            self.turn(dyaw, tag)
        self.hold(tag)

    def finish(self):
        s = self.samples[-1][3]
        self.route_to(s, self.route.S)
        x, y, yaw, _, dev = self.samples[-1]
        self.samples[-1] = (x, y, yaw, self.route.S, dev)


def _events(builder, specs, hz):
    out = []
    for tag, info in specs:
        a, b = builder.spans.get(tag, (0, 0))
        out.append(dict(info, tick_start=a, tick_end=b, t_start=round(a / hz, 3),
                        t_end=round(b / hz, 3)))
    return out


def _heading_unwrapped(route, grid):
    out, prev = [], None
    for s in grid:
        h = route.yaw(min(s, route.S - 1e-9))
        if prev is not None:
            h = prev + math.remainder(h - prev, math.tau)
        out.append(h)
        prev = h
    return out


def _offset_curve(route, offset):
    """C(s) = R(s) + k(s) * offset * N(s) with N from a heading smoothed over a window that is
    wide enough (> |offset| * turn angle) that inner corners never fold back."""
    n = max(2, math.ceil(route.S / STEP))
    grid = [route.S * i / n for i in range(n + 1)]
    heading = _heading_unwrapped(route, grid)
    step = route.S / n
    turn = max((abs(heading[min(i + max(1, round(0.05 / step)), n)] - heading[i])
                for i in range(n + 1)), default=0.0)
    half = max(1, round(max(0.05, 1.3 * abs(offset) * min(turn, math.pi)) / step / 2))
    cum = [0.0]
    for h in heading:
        cum.append(cum[-1] + h)
    pts = []
    for i, s in enumerate(grid):
        a, b = max(0, i - half), min(n, i + half)
        h = (cum[b + 1] - cum[a]) / (b - a + 1)
        k = smoothstep(s / BLEND) * smoothstep((route.S - s) / BLEND)
        rx, ry, _ = route.at(s)
        pts.append((rx - k * offset * math.sin(h), ry + k * offset * math.cos(h), s))
    return pts


def _corners(route):
    half = CORNER_WINDOW / 2
    grid, delta = [], []
    s = half
    while s <= route.S - half + 1e-12:
        a, b, c = route.at(s - half), route.at(s), route.at(s + half)
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        grid.append(s)
        delta.append(abs(math.remainder(h2 - h1, math.tau)))
        s += STEP
    limit = math.radians(CORNER_DEG)
    corners, i = [], 0
    while i < len(grid):
        if delta[i] <= limit:
            i += 1
            continue
        j = i
        while j < len(grid) and delta[j] > limit:
            j += 1
        peak = max(delta[i:j])
        top = [grid[m] for m in range(i, j) if delta[m] >= 0.98 * peak]
        corners.append(sum(top) / len(top))
        i = j
    return corners


def _overshoot(b, route, cm, events):
    d = cm / 100
    cur = 0.0
    for corner in _corners(route):
        sa = corner - 0.1
        if sa < cur + 0.05 or corner + REJOIN + 0.05 > route.S:
            continue
        tag = len(events)
        b.route_to(cur, sa)
        ax, ay, yaw_in = route.at(sa)
        reach = (corner - sa) + d
        cx, cy, _ = route.at(corner)
        px, py = ax + reach * math.cos(yaw_in), ay + reach * math.sin(yaw_in)
        b.path([(ax + (corner - sa) * math.cos(yaw_in), ay + (corner - sa) * math.sin(yaw_in),
                 corner), (px, py, corner)], tag)
        b.stop_turn(to=route.yaw(corner + 0.1), tag=tag)
        vx, vy = px - cx, py - cy
        steps = max(1, round(REJOIN / STEP))
        blend = []
        for i in range(steps + 1):
            u = REJOIN * i / steps
            rx, ry, _ = route.at(corner + u)
            w = 1 - smoothstep(u / REJOIN)
            blend.append((rx + w * vx, ry + w * vy, corner + u))
        b.path(blend, tag)
        events.append(dict(kind="overshoot", s_m=round(corner, 3), x=round(cx, 3), y=round(cy, 3),
                           overshoot_m=round(d, 3)))
        cur = corner + REJOIN


def decoys_from_map(data):
    """Dead-end decoys of a map JSON: gen_tiles 'case.decoys' (xy = two end points) or
    'plan.decisions' entries with 'decoy_end' (and optional 'junction'/'xy' start)."""
    out = []
    for d in (data.get("case") or {}).get("decoys", []) or []:
        if d.get("xy") and len(d["xy"]) == 2:
            out.append(dict(kind=d.get("kind", "decoy"), a=tuple(d["xy"][0][:2]),
                            b=tuple(d["xy"][1][:2])))
    plan = data.get("plan")
    if isinstance(plan, dict):
        for dec in plan.get("decisions", []) or []:
            if isinstance(dec, dict) and dec.get("decoy_end"):
                start = dec.get("junction") or dec.get("xy")
                out.append(dict(kind="plan", a=tuple(start[:2]) if start else None,
                                b=tuple(dec["decoy_end"][:2])))
    return out


def _decoy_geometry(route, decoy):
    """(s_x, route point X, unit direction into the arm, arm length) or None."""
    a, b = decoy["a"], decoy["b"]
    if a is None:
        d, sx, px, py = route.nearest(*b)
        a = (px, py)
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length < 0.1:
        return None
    n = max(2, math.ceil(length / 0.005))
    best = None
    for i in range(n + 1):
        t = i / n
        x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
        hit = route.nearest(x, y)
        if best is None or hit[0] < best[0][0] - 1e-3:
            best = (hit, t)
    hit, t = best
    if hit[0] > 0.05:
        return None
    _, sx, px, py = hit
    # branch: X at a, arm to b; cross: X inside, take the arm ending at b
    end = a if t > 1 - 0.02 / length and t > 0.5 else b
    dx, dy = end[0] - px, end[1] - py
    arm = math.hypot(dx, dy)
    if arm < 0.1:
        return None
    return sx, (px, py), (dx / arm, dy / arm), arm


def _decoy(b, route, k, decoys, events):
    found = []
    for decoy in decoys:
        geo = _decoy_geometry(route, decoy)
        if geo is not None and 0.1 < geo[0] < route.S - 0.1:
            found.append(geo)
    found.sort(key=lambda g: g[0])
    chosen = found if k == 0 else found[k - 1:k]
    cur = 0.0
    for sx, (px, py), (ux, uy), arm in chosen:
        if sx < cur + 0.05:
            continue
        tag = len(events)
        b.route_to(cur, sx)
        yaw_route = route.yaw(sx)
        reach = arm - DECOY_STOP
        ex, ey = px + reach * ux, py + reach * uy
        b.stop_turn(to=math.atan2(uy, ux), tag=tag)
        b.path([(px, py, sx), (ex, ey, sx)], tag)
        b.stop_turn(dyaw=math.pi, tag=tag)
        b.path([(ex, ey, sx), (px, py, sx)], tag)
        b.stop_turn(to=yaw_route, tag=tag)
        events.append(dict(kind="decoy", s_m=round(sx, 3), x=round(px, 3), y=round(py, 3),
                           end_x=round(px + arm * ux, 3), end_y=round(py + arm * uy, 3),
                           stop_x=round(ex, 3), stop_y=round(ey, 3)))
        cur = sx


def _spin(b, route, params, events):
    if "every" in params:
        arcs, s = [], params["every"]
        while s < route.S - 0.1:
            arcs.append(s)
            s += params["every"]
    else:
        arcs = [params["s"]]
    cur = 0.0
    for s in arcs:
        if not cur <= s < route.S - 0.05:
            raise ValueError(f"spin arc {s} m is outside the route (0..{route.S - 0.05:.2f} m)")
        tag = len(events)
        b.route_to(cur, s)
        b.stop_turn(dyaw=math.tau, tag=tag)
        x, y, _, _, _ = b.samples[-1]
        events.append(dict(kind="spin", s_m=round(s, 3), x=round(x, 3), y=round(y, 3)))
        cur = s


class Trajectory:
    def __init__(self, samples, events, spec, kind, params):
        self.samples, self.events, self.spec = samples, events, spec
        self.kind, self.params = kind, params

    def info(self, hz):
        return dict(mode=self.spec, kind=self.kind, params=self.params, n_ticks=len(self.samples),
                    duration_s=round(len(self.samples) / hz, 3), events=self.events)


def build(segments, arc, speed, spec, decoys=(), hz=30):
    """Trajectory for a perturbation mode, or None when the mode leaves the replay unchanged
    (none, offset 0, no corner / decoy to act on)."""
    kind, params = parse_spec(spec)
    if kind == "none" or (kind == "offset" and params["cm"] == 0):
        return None
    route = Route(segments, arc)
    b = Builder(route, speed, hz)
    events = []
    if kind == "offset":
        b.path(_offset_curve(route, params["cm"] / 100), tag=0)
        events.append(dict(kind="offset", offset_m=params["cm"] / 100, s_m=0.0,
                           note="parallel to the route, blends 0.3 m in and out"))
        b.finish()
    else:
        if kind == "overshoot":
            _overshoot(b, route, params["cm"], events)
        elif kind == "decoy":
            _decoy(b, route, params["k"], decoys, events)
        else:
            _spin(b, route, params, events)
        if not events:
            return None
        b.finish()
    return Trajectory(b.samples, _events(b, enumerate(events), hz), spec, kind, params)
