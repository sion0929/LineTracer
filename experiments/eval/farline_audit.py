"""Passively record V10 recovery events and classify their local GT geometry."""

import math

import numpy as np


def gaps(policy, line_map, path, yaw):
    """Measure discontinuities using the same support samples as the rule."""
    snap = line_map.snap
    seen = line_map.path_state_at
    indices = [i for i, p in enumerate(path) if snap(*p, policy.SUPPORT_RADIUS) is not None]
    if indices and indices[0]:
        indices.insert(0, 0)
    for left, right in zip(indices, indices[1:]):
        tip, start = path[left], path[right]
        length = math.dist(tip, start)
        if length < policy.GAP_SHORT:
            continue
        before = next((p for p in reversed(path[:left]) if math.dist(p, tip) >= 0.045), None)
        after = next((p for p in path[right + 1:] if math.dist(p, start) >= 0.045), None)
        incoming = policy.heading(before, tip) if before is not None else yaw
        outgoing = policy.heading(start, after) if after is not None else incoming
        lateral = abs(math.sin(policy.heading(tip, start) - incoming)) * length
        samples = [policy.interpolate(tip, start, k / 8) for k in (2, 3, 4, 5, 6)]
        empty = [p for p in samples if snap(*p, policy.SUPPORT_RADIUS) is None]
        if len(empty) >= 3:
            yield dict(index=(left, right), tip=tip, start=start, length=length, lateral=lateral,
                       turn_deg=math.degrees(policy.turn(incoming, outgoing)),
                       seen=sum(seen(*p) == 1 for p in empty))


class Audit:
    def __init__(self, rule, policy, route, arc, *, record_gaps=True, scan_details=False):
        self.route = route
        self.arc = arc
        self.gaps = []
        self.redirect = None
        self.pivot = None
        self.scan_start = None

        if scan_details:
            start_scan = rule.RulePlanner._approach_corner
            start_scan = getattr(start_scan, '_audit_original', start_scan)

            def observe_scan(planner, pivot, entry, rejected, **options):
                existing = planner._corner_scan
                result = start_scan(planner, pivot, entry, rejected, **options)
                if existing is None and planner._corner_scan is not None and planner._turn_request:
                    line_map = planner.node.map
                    c, s = math.cos(entry), math.sin(entry)
                    seen = sum(line_map.path_state_at(pivot[0] + d*c, pivot[1] + d*s) == 1
                               for d in (.035, .06, .09, .12, .16))
                    arm = policy.corner_arm(line_map, pivot, entry)
                    forward = None
                    if arm:
                        path, _, anchor = arm
                        k = path.index(anchor)
                        departure = policy.heading(anchor, path[min(k + 4, len(path) - 1)])
                        forward = dict(length=math.dist(pivot, anchor),
                                       lateral=abs(-(anchor[0]-pivot[0])*s + (anchor[1]-pivot[1])*c),
                                       turn_deg=math.degrees(policy.turn(entry, departure)))
                    self.scan_start = dict(pivot=pivot, entry=entry, empty_probes=int(seen),
                                           side_hint=policy.corner_turn_side(line_map, pivot, entry, rejected),
                                           forward=forward)
                return result

            observe_scan._audit_original = start_scan
            rule.RulePlanner._approach_corner = observe_scan

        def observe_gap(line_map, path, yaw, require_seen, **options):
            if options:
                return policy.disconnected_prefix(line_map, path, yaw, require_seen, **options)
            self.gaps = list(gaps(policy, line_map, path, yaw))
            for gap in self.gaps:
                selected = (gap['length'] >= policy.GAP_LONG or gap['lateral'] >= policy.GAP_LATERAL
                            or gap['turn_deg'] >= 45.0)
                if selected and (not require_seen or gap['seen'] >= 3):
                    self.pivot = gap['tip']
                    gap['rejected'] = True
                    return tuple(gap['index'])
            return None

        def observe_straight(line_map, path, yaw):
            trace = line_map.trace
            seeded = None

            def inspect_trace(x, y, heading, *args, **kwargs):
                nonlocal seeded
                seeded = heading
                return trace(x, y, heading, *args, **kwargs)

            line_map.trace = inspect_trace
            try:
                result = policy.straight_at_crossing(line_map, path, yaw)
            finally:
                line_map.trace = trace
            if result is not None:
                revised, _ = result
                i = next((i for i, pair in enumerate(zip(path, revised)) if pair[0] != pair[1]), None)
                if i and i + 2 < min(len(path), len(revised)):
                    p = i - 1
                    pivot = path[p]
                    lo, hi = max(0, p - 6), max(0, p - 2)
                    width = sum(math.dist(a, b) for a, b in zip(path[lo:hi], path[lo + 1:hi + 1]))
                    entry = policy.heading(path[lo], path[hi]) if width >= 0.045 else yaw
                    self.redirect = dict(pivot=pivot, entry_deg=math.degrees(entry),
                                         before_deg=math.degrees(policy.heading(pivot, path[i + 2])),
                                         after_deg=math.degrees(policy.heading(pivot, revised[i + 2])),
                                         trace_seed_deg=math.degrees(seeded) if seeded is not None else None)
            return result

        if record_gaps:
            rule.disconnected_prefix = observe_gap
            rule.straight_at_crossing = observe_straight

    def classify(self, xy, progress):
        """Find the local GT arm, then measure its heading change over ±16 cm."""
        lo, hi = np.searchsorted(self.arc, (progress - 0.32, progress + 0.95))
        lo, hi = max(0, lo - 1), min(len(self.arc), hi + 1)
        distances = np.linalg.norm(self.route[lo:hi] - xy, axis=1)
        if distances.size == 0:
            return 'unmatched', None
        k = int(np.argmin(distances))
        if distances[k] > 0.16:
            return 'unmatched', None
        station = self.arc[lo + k]
        positions = station + np.linspace(-0.16, 0.16, 9)
        xy = np.column_stack([np.interp(positions, self.arc, dim) for dim in self.route.T])
        step = np.diff(xy, axis=0)
        headings = np.unwrap(np.arctan2(step[:, 1], step[:, 0])[np.linalg.norm(step, axis=1) > 1e-6])
        bend = math.degrees(float(np.ptp(headings))) if len(headings) >= 2 else 0.0
        terrain = ('right_angle' if 70 <= bend <= 110 else 'straight_gentle' if bend <= 35
                   else 'other_turn')
        return terrain, float(station)


    def visible_after(self, pivot, progress, pose, grid, valid, line):
        """Count GT samples in the recorded effective BEV beyond the scan pivot."""
        _, station = self.classify(pivot, progress)
        if station is None:
            return None
        stations = station + np.arange(.04, .51, .02)
        points = np.column_stack([np.interp(stations, self.arc, dim) for dim in self.route.T])
        rel = points - pose[:2]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        fwd, lat = rel @ (c, s), rel @ (-s, c)
        row, col = np.rint(np.array([grid['x_far_m'] - fwd, grid['y_half_m'] - lat])
                            / grid['res_m']).astype(int)
        h, w = valid.shape
        keep = (0 <= row) & (row < h) & (0 <= col) & (col < w) & (stations <= self.arc[-1])
        indices = np.flatnonzero(keep)
        visible = [i for i in indices if valid[row[i], col[i]]]
        painted = sum(bool(line[max(0, row[i]-2):row[i]+3, max(0, col[i]-2):col[i]+3].any())
                      for i in visible)
        return dict(visible=len(visible), painted=painted, total=int(sum(stations <= self.arc[-1])))
