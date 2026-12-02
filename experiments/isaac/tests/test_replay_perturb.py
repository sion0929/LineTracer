import math
import unittest

from experiments.isaac import drive_core, replay_perturb

HZ = drive_core.HZ


def make_route():
    # straight 2 m along +x, 90 deg corner at (2, 0), 2 m along +y; 2 cm spacing
    pts = [(0.02 * i, 0.0) for i in range(101)] + [(2.0, 0.02 * i) for i in range(1, 101)]
    arc = [0.02 * i for i in range(len(pts))]
    return drive_core.Score(pts, arc, 1e6)


DECOY = [dict(kind="branch", a=(1.0, 0.0), b=(1.0, 0.30))]


def run(mode, speed=0.2, ramps=(), decoys=DECOY):
    score = make_route()
    replay = drive_core.Replay(score, list(ramps), 0.02, speed, mode, decoys)
    n = len(replay.trajectory.samples) if replay.trajectory else 5000
    return score, replay, [replay.at_tick(t) for t in range(n)]


def dist_to_route(score, x, y):
    return replay_perturb.Route(score.segments, score.arc).nearest(x, y)[0]


def steps(poses):
    return [math.hypot(b[0].x - a[0].x, b[0].y - a[0].y) for a, b in zip(poses, poses[1:])]


class PerturbTest(unittest.TestCase):
    def test_none_equals_old_replay(self):
        score = make_route()
        ramp = dict(x=[0, 1, 1.5, 2], y=[-0.2, 0.2], height_m=0.1)
        new = drive_core.Replay(score, [ramp], 0.02, 0.3, "none")
        self.assertIsNone(new.trajectory)
        self.assertIsNone(new.perturb_info())
        arc = score.arc
        for tick in range(0, 700, 7):
            d = min(tick * 0.3 / HZ, arc[-1])
            i = min(drive_core.bisect_right(arc, d) - 1, len(arc) - 2)
            ax, ay, dx, dy, _, length = score.segments[i]
            f = (d - arc[i]) / length
            x, y, yaw = ax + f * dx, ay + f * dy, math.atan2(dy, dx)
            z = 0.02 + drive_core.ground_height([ramp], x, y)
            want = (drive_core.Pose(x, y, z, drive_core.ground_pitch([ramp], x, y, yaw), yaw), d)
            self.assertEqual(new.at_tick(tick), want)

    def test_offset_lateral_and_no_jumps(self):
        for cm in (5, -10):
            score, replay, poses = run(f"offset:{cm}")
            for pose, s in poses:
                if 0.6 < s < 1.2 or 2.5 < s < 3.5:   # straights away from blends and the corner
                    side = (pose.y if s < 2 else -pose.x + 2)  # left of +x is +y; left of +y is -x
                    self.assertAlmostEqual(side, cm / 100, delta=0.01)
            self.assertEqual(poses[-1][1], score.arc[-1])
            self.assertAlmostEqual(dist_to_route(score, poses[-1][0].x, poses[-1][0].y), 0, delta=0.01)
            self.assertLess(max(steps(poses)), 2 * 0.2 / HZ)
            self.assertLess(max(p[1] for p in poses[:-1]), score.arc[-1])

    def test_overshoot(self):
        score, replay, poses = run("overshoot:15")
        past = [p[0].x - 2.0 for p, _ in zip(poses, poses) if p[0].y < 0.05 and p[0].x > 2.0]
        self.assertGreater(max(past), 0.14)
        self.assertLess(max(past), 0.16)
        self.assertGreaterEqual(max(past), 0.10)
        after = [p for p in poses if p[1] > 2.0 + 0.5 + 1e-6]
        for pose, _ in after:
            self.assertLess(dist_to_route(score, pose.x, pose.y), 0.02)
        self.assertEqual(len(replay.perturb_info()["events"]), 1)
        self.assertLess(max(steps(poses)), 2 * 0.2 / HZ)
        yaws = [p[0].yaw for p in poses]
        turn = max(abs(math.remainder(b - a, math.tau)) for a, b in zip(yaws, yaws[1:]))
        self.assertLessEqual(turn * HZ, 1.5)

    def test_decoy(self):
        score, replay, poses = run("decoy:1")
        end = (1.0, 0.30)
        closest = min(math.hypot(p.x - end[0], p.y - end[1]) for p, _ in poses)
        self.assertLessEqual(closest, 0.06)
        self.assertGreater(closest, 0.03)
        ev = replay.perturb_info()["events"][0]
        i = ev["tick_end"]
        self.assertLess(dist_to_route(score, poses[i][0].x, poses[i][0].y), 0.01)
        self.assertGreater(max(dist_to_route(score, p.x, p.y) for p, _ in poses), 0.2)
        self.assertEqual(poses[-1][1], score.arc[-1])
        self.assertLess(max(steps(poses)), 2 * 0.2 / HZ)

    def test_decoy_missing_is_plain_replay(self):
        score, replay, _ = run("decoy:1", decoys=[])
        self.assertIsNone(replay.trajectory)
        _, replay2, _ = run("decoy:2")
        self.assertIsNone(replay2.trajectory)

    def test_plan_decoy_end(self):
        data = {"plan": {"decisions": [{"decoy_end": [1.0, 0.3], "junction": [1.0, 0.0]}]}}
        found = replay_perturb.decoys_from_map(data)
        _, replay, poses = run("decoy:1", decoys=found)
        self.assertLessEqual(min(math.hypot(p.x - 1.0, p.y - 0.3) for p, _ in poses), 0.06)

    def test_spin(self):
        score, replay, poses = run("spin:1.0")
        ev = replay.perturb_info()["events"][0]
        window = poses[ev["tick_start"]:ev["tick_end"] + 1]
        xs = {(round(p.x, 9), round(p.y, 9)) for p, _ in window}
        self.assertEqual(len(xs), 1)
        total = sum(math.remainder(b[0].yaw - a[0].yaw, math.tau) for a, b in zip(window, window[1:]))
        self.assertAlmostEqual(total, math.tau, places=6)
        self.assertLessEqual(max(abs(math.remainder(b[0].yaw - a[0].yaw, math.tau))
                                 for a, b in zip(window, window[1:])) * HZ, 1.5)
        self.assertLess(max(steps(poses)), 2 * 0.2 / HZ)
        _, rep2, _ = run("spin:every1.5")
        self.assertEqual(len(rep2.perturb_info()["events"]), 2)

    def test_speeds_and_ramps(self):
        ramp = dict(x=[0.6, 1.0, 1.4, 1.8], y=[-0.2, 0.2], height_m=0.06)
        for speed in (0.3, 0.4):
            for mode in ("offset:5", "overshoot:15", "decoy:1", "spin:1.0"):
                score, replay, poses = run(mode, speed, [ramp])
                nominal = speed / HZ
                self.assertLess(max(steps(poses)), 2 * nominal, (mode, speed))
                self.assertLessEqual(max(steps(poses)), nominal + 1e-9, (mode, speed))
                self.assertGreater(max(p.z for p, _ in poses), 0.02 + 0.05)
                self.assertGreater(max(abs(p.pitch) for p, _ in poses), 0.1)

    def test_parse_errors(self):
        for bad in ("offset", "offset:x", "overshoot:-1", "decoy:0", "spin:", "wobble:1"):
            with self.assertRaises(ValueError):
                replay_perturb.parse_spec(bad)


if __name__ == "__main__":
    unittest.main()
