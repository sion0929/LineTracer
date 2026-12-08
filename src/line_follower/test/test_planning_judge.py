"""JudgePlanner (planning/judge.py): finish-T shape check and the blind-hole rule on drawn maps.

The robot drives +x along y = 0. Cells are drawn straight into LineMap.grid / .seen.
"""
import math

import numpy as np
import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.planning.judge import JudgePlanner  # noqa: E402


class Node(Frames):
    def __init__(self):
        self.map = LineMap()
        self.pose = (0.0, 0.0, 0.0)
        self.travel = 5.0
        self.path, self.path_end, self.t_point = [], 'open', None

    def has_parameter(self, name):
        return False


def cell(x, y):
    return int(round(y / RES)) + C0, int(round(x / RES)) + C0


def draw(m, x0, y0, x1, y1, w=0.02):
    """Line (x0, y0)-(x1, y1), w wide, into grid; everything within 0.6 m seen."""
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / (RES / 2)) + 1
    r = int(w / 2 / RES)
    for t in np.linspace(0, 1, n):
        i, j = cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        m.grid[i - r:i + r + 1, j - r:j + r + 1] = 255


def see(m, x0, x1, y0, y1):
    i0, j0 = cell(x0, y0)
    i1, j1 = cell(x1, y1)
    m.seen[i0:i1 + 1, j0:j1 + 1] = 255


def stem(xbar):
    return [(x, 0.0) for x in np.arange(0.0, xbar + 1e-9, 0.02)]


@pytest.fixture
def judge():
    node = Node()
    see(node.map, -0.2, 1.2, -0.6, 0.6)
    draw(node.map, 0.0, 0.0, 0.5, 0.0)
    return JudgePlanner(node), node


def test_finish_bar_is_accepted(judge):
    j, node = judge
    draw(node.map, 0.5, -0.10, 0.5, 0.10)              # 20 cm finish bar
    ok, why = j.finish_shape(stem(0.49))
    assert ok, why


def test_long_crossing_is_not_a_finish(judge):
    j, node = judge
    draw(node.map, 0.5, -0.40, 0.5, 0.40)              # crossing line, ±40 cm
    ok, why = j.finish_shape(stem(0.49))
    assert not ok and why.startswith('arm long')


def test_broken_crossing_is_not_a_finish(judge):
    j, node = judge
    for y in (-0.40, -0.25, -0.10, 0.05, 0.20):        # paint gaps of 3 cm
        draw(node.map, 0.5, y, 0.5, y + 0.12)
    ok, why = j.finish_shape(stem(0.49))
    assert not ok


def test_shadow_blob_is_not_a_finish(judge):
    j, node = judge
    draw(node.map, 0.5, -0.10, 0.5, 0.10, w=0.07)       # 7 cm thick
    ok, why = j.finish_shape(stem(0.47))
    assert not ok and why in ('thick', 'line beyond')


def test_far_bar_waits(judge):
    j, node = judge
    node.pose = (-0.5, 0.0, 0.0)                         # bar 1.0 m ahead
    draw(node.map, 0.5, -0.10, 0.5, 0.10)
    assert j.finish_shape(stem(0.49)) == (False, 'far')


def test_dead_end_branch_switches_to_line_beyond_blind_hole():
    node = Node()
    m = node.map
    see(m, -0.2, 1.2, -0.6, 0.6)
    m.seen[cell(0.0, -0.05)[0]:cell(0.0, 0.05)[0] + 1, cell(0.04, 0)[1]:cell(0.28, 0)[1]] = 0  # blind hole
    draw(m, 0.30, 0.0, 1.0, 0.0)                        # the route straight on, past the hole
    draw(m, 0.02, -0.02, 0.02, -0.30)                   # decoy branch to the right, dead end
    node.path = [(0.02, -y) for y in np.arange(0.02, 0.30, 0.02)]
    j = JudgePlanner(node)
    assert j.dead_end(node.path)
    alt = j.through_blind()
    assert alt is not None
    pts, end = alt
    assert max(abs(p[1]) for p in pts) < 0.03 and pts[-1][0] > 0.5


def test_committed_turn_at_crossing_goes_straight():
    """Path turned right at a crossing before the straight arm was seen; now it is: straight."""
    node = Node()
    m = node.map
    see(m, -0.2, 1.2, -0.6, 0.6)
    draw(m, 0.0, 0.0, 1.0, 0.0)                         # route straight on (+x)
    draw(m, 0.3, 0.4, 0.3, -0.4)                        # crossing line
    node.path = [(x, 0.0) for x in np.arange(0.0, 0.30, 0.02)] + [(0.3, -y) for y in np.arange(0.02, 0.40, 0.02)]
    j = JudgePlanner(node)
    assert j.straight_through(node.path)
    assert node.path[-1][0] > 0.5 and max(abs(p[1]) for p in node.path) < 0.03


def test_real_corner_keeps_turning():
    node = Node()
    m = node.map
    see(m, -0.2, 1.2, -0.6, 0.6)
    draw(m, 0.0, 0.0, 0.3, 0.0)
    draw(m, 0.3, 0.0, 0.3, -0.4)                        # corner, nothing straight on
    node.path = [(x, 0.0) for x in np.arange(0.0, 0.30, 0.02)] + [(0.3, -y) for y in np.arange(0.02, 0.40, 0.02)]
    j = JudgePlanner(node)
    assert not j.straight_through(node.path)


def test_corner_link_follows_the_corner_not_the_chord():
    """Line ahead found across the heading (corner vertex in the blind zone): the link goes
    along the heading to the corner and then along the line, not diagonally."""
    node = Node()
    m = node.map
    see(m, 0.3, 1.2, -0.6, 0.6)                         # blind zone: nothing seen before 0.3 m
    draw(m, 0.25, 0.0, 0.25, -0.5)                      # route turns right at x = 0.25
    m.seen[:, :] = 0
    see(m, 0.0, 1.2, -0.6, -0.08)                       # only the part of the new leg 8+ cm aside seen
    m.grid[cell(0.25, -0.05)[0]:cell(0.25, 0.05)[0] + 1, :] = 0
    draw(m, 0.25, -0.10, 0.25, -0.5)
    j = JudgePlanner(node)
    link, anchor = j.acquire()
    assert anchor is not None
    pts = np.asarray(link)
    # the link reaches x ~ 0.2 before it bends: no point of the chord's interior at x < 0.15, y < -0.05
    assert not np.any((pts[:, 0] < 0.15) & (pts[:, 1] < -0.05))
    assert j.n_corner == 1


def test_loop_corner_entry_is_not_a_crossing():
    """Loop-corner entry: the line leaves tangentially into a small circle (r 8 cm); the
    straight piece beyond belongs to a later part of the track: keep following the circle."""
    node = Node()
    m = node.map
    see(m, -0.2, 1.2, -0.6, 0.6)
    draw(m, 0.0, 0.0, 1.0, 0.0)
    r, cx, cy = 0.08, 0.3, -0.08                         # circle tangent to the line at x = 0.3
    arc = [(cx + r * math.sin(a), cy + r * math.cos(a)) for a in np.linspace(0, math.pi, 25)]
    for (ax, ay), (bx, by) in zip(arc, arc[1:]):
        draw(m, ax, ay, bx, by)
    node.path = [(x, 0.0) for x in np.arange(0.0, 0.30, 0.02)] + arc[1:]
    j = JudgePlanner(node)
    assert not j.straight_through(node.path)


def test_bent_stem_is_not_a_finish(judge):
    """A path curving into a short bar (loop-corner arc drawn bent) is not a finish."""
    j, node = judge
    draw(node.map, 0.5, -0.10, 0.5, 0.10)
    stem_bent = [(x, 0.0) for x in np.arange(0.0, 0.38, 0.02)] + \
        [(0.38 + 0.11 * math.sin(a), 0.11 * (1 - math.cos(a))) for a in np.linspace(0.1, 0.6, 6)]
    ok, why = j.finish_shape(stem_bent)
    assert not ok


def test_round_corners_cuts_a_square_corner():
    node = Node()
    j = JudgePlanner(node)
    pts = [(x * 0.02, 0.0) for x in range(15)] + [(0.28, -y * 0.02) for y in range(1, 15)]
    r = j.round_corners(pts)
    # the vertex (0.28, 0) is not on the rounded path; the path still starts and ends where it did
    assert min(math.hypot(p[0] - 0.28, p[1]) for p in r) > 0.01
    assert r[0] == pts[0] and r[-1] == pts[-1]
    assert JudgePlanner(node, off='noround').ROUND_ON is False


def _stub_gap(gap_seen=False, end=0.10, resume=0.22):
    """Robot just came out of a corner: its path ends on a short stub (to x = end, line cells 2 cm
    further), the ground up to `resume` was never seen (blind zone during the turn) and the line
    resumes at `resume`, seen from afar. gap_seen=True: the camera looked at the gap, saw no line."""
    node = Node()
    m = node.map
    see(m, -0.2, 1.3, -0.6, 0.6)
    i0, j0 = cell(end + 0.025, -0.3)
    i1, j1 = cell(resume - 0.015, 0.3)
    m.seen[i0:i1 + 1, j0:j1 + 1] = 255 if gap_seen else 0
    draw(m, 0.0, 0.0, end + 0.01, 0.0)                  # the stub the path ends on
    draw(m, resume, 0.0, resume + 0.7, 0.0)             # the line beyond the unseen gap
    node.path = [(x, 0.0) for x in np.arange(0.0, end + 0.001, 0.02)]
    node.path_end = 'open'
    return JudgePlanner(node), node


def test_link_unseen_skips_the_stub_the_path_ends_on():
    """The first line cell on every ray is the tail of the path's own stub (3 cm past the end).
    It must not hide the line beyond the unseen blind-zone gap (V3 logs 0001 5.08 m, 0007 5.50 m,
    0019 3.30 m: path 0.10-0.12 m long, open, so control braked to ~0.06-0.14 m/s)."""
    j, node = _stub_gap()
    assert j.link_unseen()
    assert node.path[-1][0] > 0.5 and max(abs(p[1]) for p in node.path) < 0.02


def test_link_unseen_does_not_cross_seen_empty_gap():
    """Same shape, but the camera saw the gap empty: a real break, no link."""
    j, node = _stub_gap(gap_seen=True)
    assert not j.link_unseen()
    assert node.path[-1][0] < 0.11


def test_link_unseen_stub_skip_only_from_the_blind_zone():
    """Path end already inside the camera view (x 0.40 > X_NEAR 0.31): unseen ground there is not
    the blind zone (V3: 11 of the 12 wrong stub-skip joins), so no look past the stub."""
    j, node = _stub_gap(end=0.40, resume=0.52)
    assert not j.link_unseen()
    assert node.path[-1][0] < 0.41


def test_link_unseen_stub_skip_needs_the_line_near_the_view_edge():
    """Path end in the blind zone, but the line resumes far past the near edge of the view
    (0.55 m > X_NEAR + 0.12): not the blind-zone gap, no link."""
    j, node = _stub_gap(end=0.10, resume=0.55)
    assert not j.link_unseen()


def test_link_unseen_stub_skip_switch():
    """'judge:link_stub_blind=0' restores the old behaviour (never look past the stub)."""
    j, node = _stub_gap()
    j = JudgePlanner(node, off='link_stub_blind=0')
    assert j.LINK_STUB_BLIND is False
    assert not j.link_unseen()
