#!/usr/bin/env python3
r"""Offline planning grader: replay perception logs into LineMap, run a planner each frame,
score the local path against the ground-truth centerline. No ROS, no simulator.

Usage (repository root; maps first: bash experiments/worlds/make_decoy1000.sh 0):
  python3 experiments/planning/offline_eval.py experiments/planning_logs/V3-NearRule640Hill \
      --planner rule --runs 0:20 --jobs 8 --out experiments/planning/results/rule_v3.json

Per frame (frames the map node used; the planner runs after each map update, as planning_node):
  * the robot pose comes from the log (it followed the GT route at 0.2 m/s), so the run is
    open loop: a bad path does not steer the robot. When the path start is > DERAIL m from the
    robot, the frame counts as 'derail' and the path memory is cleared (closed loop would have
    driven off; here we resync so one mistake does not poison the rest of the run).
  * GT window = centerline arc [s_robot - 0.05, s_robot + 2.0] (s_robot tracked monotonically,
    so the second pass of a crossing is not confused with the first); every path point is
    scored against that window.
Metrics: err_near (max lateral error of path points 0-0.30 m ahead, what control tracks),
  wrong (a point within 0.6 m of path length is > 5 cm off GT), good_len (path length
  before the first > 3 cm point), lost (path shorter than 5 cm), replan ms, finish T.
Runtime uses no GT (R1): GT only enters the scoring below.
"""
import argparse
import json
import math
import os
import sys
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
# LF_SRC: another copy of src/line_follower (try planner changes while a bench batch reads src/)
sys.path.insert(0, os.environ.get('LF_SRC') or str(ROOT / 'src/line_follower'))

DERAIL = 0.15        # path start this far from the robot = planner lost the robot
WRONG = 0.05         # path point this far from GT = wrong line
GOOD = 0.03          # path is "good" up to the first point this far off
NEAR = 0.30          # control's horizon for err_near [m of path length]
WRONG_HORIZON = 0.6  # wrong only counts in the first 0.6 m of path


def set_grid_env(meta):
    g = meta['grid']
    os.environ['LF_X_NEAR'] = str(g['x_near_m'])
    os.environ['LF_X_FAR'] = str(g['x_far_m'])
    os.environ['LF_Y_HALF'] = str(g['y_half_m'])


class _Param:
    def __init__(self, value):
        self.value = value


class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(msg)

    warning = error = debug = info


class _Controller:
    def confirm_finish(self, path, observation):
        return None                  # legacy rule: travel > finish_min_dist


class FakeNode:
    """What a planner reads from planning_node (split/planning_node.py), without ROS."""

    def __init__(self, overrides=None):
        from line_follower import node_core
        self.params = {}
        node_core.rng = lambda *a, **k: None          # ParameterDescriptor needs ROS
        if node_core.ParameterDescriptor is None:      # no rcl_interfaces here
            node_core.ParameterDescriptor = lambda *a, **k: None
        node_core.declare_follower_parameters(self)
        for k, v in (overrides or {}).items():
            self.params[k] = v
        self.logger = _Logger()
        self.pose = None
        self.travel = 0.0
        self.pitch_f = 0.0
        self.rocking = False
        self.path = []
        self.path_end = 'open'
        self.t_point = None
        self.last_observation = None
        self.restorer = None
        self.controller = _Controller()

    # rclpy.Node surface used by planners
    def declare_parameter(self, name, value=None, descriptor=None):
        self.params[name] = value

    def get_parameter(self, name):
        return _Param(self.params[name])

    def has_parameter(self, name):
        return name in self.params

    def get_logger(self):
        return self.logger

    def to_odom(self, x, y, pose=None):
        px, py, th = pose or self.pose
        return (px + x * math.cos(th) - y * math.sin(th), py + x * math.sin(th) + y * math.cos(th))

    def to_robot(self, X, Y, pose=None):
        px, py, th = pose or self.pose
        dx, dy = X - px, Y - py
        return (dx * math.cos(th) + dy * math.sin(th), -dx * math.sin(th) + dy * math.cos(th))


def make_map(node):
    from line_follower.line_map import LineMap
    names = ('map_mode', 'map_l_hit', 'map_l_miss', 'map_l_min', 'map_l_max', 'map_l_thresh',
             'map_near_priority', 'map_near_margin', 'map_near_erase', 'map_far_confirm', 'map_far_conf',
             'map_miss_confirm', 'map_edge_guard', 'map_far_miss_keep', 'map_path_map', 'map_planning_layer')
    return LineMap(**{n: node.params[n] for n in names if n in node.params})


class Centerline:
    """GT polyline in odom with arc length; seg_dist to an arc window."""

    def __init__(self, pts_world, origin):
        ox, oy, oth = origin
        c, s = math.cos(oth), math.sin(oth)
        p = np.asarray(pts_world, float)[:, :2] - (ox, oy)
        self.p = np.column_stack((c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1]))
        d = np.hypot(*np.diff(self.p, axis=0).T)
        self.s = np.concatenate(([0.0], np.cumsum(d)))
        self.s_robot = 0.0

    def window(self, s0, s1):
        i0 = max(0, int(np.searchsorted(self.s, s0)) - 1)
        i1 = min(len(self.p), int(np.searchsorted(self.s, s1)) + 1)
        return self.p[i0:i1]

    def track(self, xy):
        """Advance s_robot to the nearest arc point within [s_robot - 0.1, s_robot + 0.5]."""
        a, b = self.s_robot - 0.1, self.s_robot + 0.5
        sel = np.nonzero((self.s >= a) & (self.s <= b))[0]
        if len(sel) == 0:
            return self.s_robot
        d = np.hypot(self.p[sel, 0] - xy[0], self.p[sel, 1] - xy[1])
        self.s_robot = max(self.s_robot, float(self.s[sel[int(np.argmin(d))]]))
        return self.s_robot


def seg_dist(q, poly):
    """Distance from points q (N,2) to polyline poly (M,2)."""
    if len(poly) < 2:
        return np.hypot(*(q - poly[0]).T) if len(poly) else np.full(len(q), np.inf)
    a, b = poly[:-1], poly[1:]
    ab = b - a
    L2 = np.maximum((ab ** 2).sum(1), 1e-12)
    t = np.clip(((q[:, None, :] - a[None]) * ab[None]).sum(2) / L2[None], 0, 1)
    proj = a[None] + t[..., None] * ab[None]
    return np.hypot(*(q[:, None, :] - proj).transpose(2, 0, 1)).min(1)


def score_path(path, gt, s_robot):
    """Per-frame metrics of one local path."""
    if len(path) < 2:
        return dict(lost=1, wrong=0, err_near=np.nan, good_len=0.0, plen=0.0)
    p = np.asarray(path, float)
    seg = np.hypot(*np.diff(p, axis=0).T)
    acc = np.concatenate(([0.0], np.cumsum(seg)))
    plen = float(acc[-1])
    win = gt.window(s_robot - 0.05, s_robot + plen + 0.5)
    e = seg_dist(p, win)
    near = acc <= NEAR
    bad = np.nonzero(e > GOOD)[0]
    good_len = float(acc[bad[0]]) if len(bad) else plen
    wrong = int(np.any((e > WRONG) & (acc <= WRONG_HORIZON)))
    return dict(lost=int(plen < 0.05), wrong=wrong, err_near=float(e[near].max()),
                good_len=good_len, plen=plen)


def load_params(path):
    """follower_node parameters of a ROS params yaml (e.g. src/line_follower/config/rule.yaml)."""
    if not path:
        return {}
    import yaml
    doc = yaml.safe_load(Path(path).read_text())
    out = {}
    for key in ('/**', 'follower_node'):
        out.update((doc.get(key) or {}).get('ros__parameters', {}) or {})
    return out


def run_meta(run_dir):
    """(map json, odom origin [x, y, yaw] in world) of an Isaac log run or a Gazebo bench run."""
    job = json.loads((Path(run_dir) / 'job.json').read_text())
    m = job['map']
    if m.startswith('/ws/'):
        m = m[len('/ws/'):]                       # bench ran in the lab container
    m = (ROOT / m).with_suffix('.json')
    if m.is_file():
        gmap = json.loads(m.read_text())
    else:                                         # e.g. the official track: bench's gt.npy + SDF spawn
        gt = np.load(Path(run_dir) / 'gt.npy')
        import re
        sdf = m.with_suffix('.sdf').read_text()
        k = sdf.index('turtlebot3_waffle_pi')
        pose = [float(v) for v in re.search(r'<pose>([^<]+)</pose>', sdf[k:]).group(1).split()]
        gmap = {'centerline': gt[:, :2].tolist(), 'start_pose': pose}
    if 'odom_origin' in job:
        origin = job['odom_origin']
    else:
        sp = gmap['start_pose']                  # Gazebo spawn pose = odom origin
        origin = [sp[0], sp[1], sp[5]]
    return gmap, origin, job


def run_one(args):
    run_dir, planner_name, overrides, every, params = args
    run_dir = Path(run_dir)
    # the BEV grid (vision.X_FAR ...) is read at import: set it before any line_follower import
    set_grid_env(json.loads((run_dir / 'perception_log/meta.json').read_text()))
    from line_follower import vision
    from line_follower.perception.log import load as load_log
    meta, d = load_log(run_dir / 'perception_log')
    g = meta['grid']
    assert (vision.X_FAR, vision.Y_HALF, vision.BH, vision.BW) == (g['x_far_m'], g['y_half_m'], *g['shape']), \
        'BEV grid mismatch: run one worker process per grid (spawn)'
    from line_follower import line_map as lm
    from line_follower.planning import make_planner
    gmap, origin, job = run_meta(run_dir)
    gt = Centerline(gmap['centerline'], origin)

    ov = {'map_mode': meta['settings'].get('map_mode') or 'legacy'}
    ov.update(load_params(params))
    ov.update(overrides)
    node = FakeNode(ov)
    node.map = make_map(node)
    lm.WIDE_TURNS = bool(node.params.get('trace_wide', False))
    node.planner = make_planner(planner_name, node)

    rows, ms = [], []
    derails = 0
    finish = None
    used = np.nonzero(d['used'])[0]
    for k, i in enumerate(used):
        node.map.update(d['line'][i].astype(np.uint8) * 255, d['valid'][i].astype(np.uint8) * 255,
                        tuple(d['pose'][i]))
        node.pose = tuple(float(v) for v in d['pose'][i])
        node.travel = float(d['travel'][i])
        t0 = time.perf_counter()
        node.planner.replan()
        ms.append((time.perf_counter() - t0) * 1e3)
        s_r = gt.track(node.pose[:2])
        if node.t_point is not None and finish is None:
            finish = dict(travel=node.travel, s=s_r, gt_len=float(gt.s[-1]),
                          err=float(seg_dist(np.asarray([node.t_point]), gt.p[-2:])[0]))
        if node.path and math.hypot(node.path[0][0] - node.pose[0], node.path[0][1] - node.pose[1]) > DERAIL:
            derails += 1
            rows.append(dict(frame=int(i), s=s_r, lost=0, wrong=1, err_near=np.nan, good_len=0.0,
                             plen=0.0, derail=1))
            node.path, node.path_end = [], 'open'
            continue
        if k % every == 0:
            r = score_path(node.path, gt, s_r)
            r.update(frame=int(i), s=s_r, derail=0)
            rows.append(r)

    arr = lambda key: np.array([r[key] for r in rows], float)  # noqa: E731
    en = arr('err_near')
    gt_len = float(gt.s[-1])
    summary = dict(
        run=run_dir.name, frames=len(rows), gt_len=gt_len,
        lost=float(arr('lost').mean()), wrong=float(arr('wrong').mean()), derails=derails,
        err_near_mean_cm=float(np.nanmean(en) * 100), err_near_p95_cm=float(np.nanpercentile(en, 95) * 100),
        good_len_mean=float(arr('good_len').mean()),
        ms_p50=float(np.percentile(ms, 50)), ms_p95=float(np.percentile(ms, 95)),
        finish=finish,
        finish_ok=bool(finish is not None and finish['err'] < 0.10 and finish['s'] > gt_len - 1.5),
        # where along the route the path went wrong (arc s, m) -> look at those spots first
        wrong_s=[round(r['s'], 2) for r in rows if r['wrong']][:200],
    )
    return summary


def pick_runs(batch, spec):
    runs = sorted(p for p in Path(batch).iterdir() if (p / 'perception_log' / 'meta.json').is_file())
    if spec:
        a, b = (int(x) if x else None for x in spec.split(':'))
        runs = runs[a:b]
    return runs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('batch', help='folder of runs (each with perception_log/ and job.json); a bench output works too')
    ap.add_argument('--planner', default='rule')
    ap.add_argument('--runs', default='', help='slice of the sorted run list, e.g. 0:20')
    ap.add_argument('--set', nargs='*', default=[], help='parameter overrides name=value (json values)')
    ap.add_argument('--params', default='', help='ROS params yaml the run used (Gazebo runs: src/line_follower/config/rule.yaml)')
    ap.add_argument('--every', type=int, default=3, help='score every Nth frame (planner runs every frame)')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    ov = {}
    for kv in a.set:
        k, v = kv.split('=', 1)
        try:
            ov[k] = json.loads(v)
        except json.JSONDecodeError:
            ov[k] = v
    runs = pick_runs(a.batch, a.runs)
    t0 = time.time()
    with get_context('spawn').Pool(a.jobs) as pool:      # fresh import per worker (grid env)
        res = pool.map(run_one, [(str(r), a.planner, ov, a.every, a.params) for r in runs], chunksize=1)
    print(f'{"run":28s} {"wrong%":>7s} {"lost%":>6s} {"derail":>6s} {"errN cm":>8s} {"p95":>6s} '
          f'{"good m":>6s} {"ms95":>5s} finish')
    for r in res:
        print(f'{r["run"]:28s} {100 * r["wrong"]:7.1f} {100 * r["lost"]:6.1f} {r["derails"]:6d} '
              f'{r["err_near_mean_cm"]:8.2f} {r["err_near_p95_cm"]:6.2f} {r["good_len_mean"]:6.2f} '
              f'{r["ms_p95"]:5.1f} {"ok" if r["finish_ok"] else ("early/bad" if r["finish"] else "-")}')
    tot = dict(
        planner=a.planner, overrides=ov, batch=a.batch, n=len(res),
        wrong=float(np.mean([r['wrong'] for r in res])),
        lost=float(np.mean([r['lost'] for r in res])),
        derails=int(sum(r['derails'] for r in res)),
        runs_with_derail=int(sum(r['derails'] > 0 for r in res)),
        err_near_mean_cm=float(np.mean([r['err_near_mean_cm'] for r in res])),
        good_len_mean=float(np.mean([r['good_len_mean'] for r in res])),
        ms_p95_max=float(max(r['ms_p95'] for r in res)),
        finish_ok=int(sum(r['finish_ok'] for r in res)),
        seconds=round(time.time() - t0, 1),
    )
    print('TOTAL', json.dumps(tot))
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(dict(total=tot, runs=res), indent=1))


if __name__ == '__main__':
    main()
