"""Integration 0.21: with every new option off the code behaves like main fc4063af.

(a) defaults of all new options are off, (b) planner paths and (c) LineMap grid / seen are
byte-identical to fc4063af. The fc4063af tree is extracted with `git archive` and the same
scenario script runs in a subprocess against each tree (same package name, different
PYTHONPATH). Skipped cleanly if the commit is not in this repository.
"""
import json
import os
import subprocess
import sys
import tarfile
import io
from pathlib import Path

import pytest

pytest.importorskip('cv2')

BASE = 'fc4063af'
ROOT = Path(__file__).resolve().parents[3]

SCENARIO = r'''
import hashlib, json, math, sys, types
from types import SimpleNamespace
import numpy as np
from line_follower import vision
from line_follower.line_map import LineMap, C0, RES
from line_follower.node_core import Frames
from line_follower.planning import make_planner

# fake line_follower_interfaces so publish_local_path can be observed offline (no ROS here)
_pkg = types.ModuleType('line_follower_interfaces')
_msg = types.ModuleType('line_follower_interfaces.msg')
class PathPoint:
    def __init__(self):
        self.x = self.y = 0.0; self.source = 0; self.confidence = self.uncertainty = 0.0
class LocalPath:
    def __init__(self):
        self.header = SimpleNamespace(frame_id='', stamp=None); self.valid_until = None
        self.points = []; self.target_point = SimpleNamespace(x=0.0, y=0.0)
        self.target_heading = 0.0; self.speed_limit = 0.0; self.mode = SimpleNamespace(value=0)
_msg.PathPoint = PathPoint; _msg.LocalPath = LocalPath; _pkg.msg = _msg
sys.modules['line_follower_interfaces'] = _pkg
sys.modules['line_follower_interfaces.msg'] = _msg

class Pub:
    def __init__(self): self.msgs = []
    def publish(self, m): self.msgs.append(m)

def masks(segs):
    rows, cols = np.arange(vision.BH), np.arange(vision.BW)
    xs = vision.X_FAR - (rows[:, None] + 0.5) * vision.RES + 0.0 * cols[None, :]
    ys = vision.Y_HALF - (cols[None, :] + 0.5) * vision.RES + 0.0 * rows[:, None]
    line = np.zeros(xs.shape, np.uint8)
    for x0, y0, x1, y1, w in segs:
        dx, dy = x1 - x0, y1 - y0
        t = np.clip(((xs - x0) * dx + (ys - y0) * dy) / (dx * dx + dy * dy), 0, 1)
        line[np.hypot(xs - x0 - t * dx, ys - y0 - t * dy) < w] = 255
    return line, np.full(xs.shape, 255, np.uint8)

def h(a):
    return hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()

out = {}
# (c) LineMap
m = LineMap()
frames = [((0.0, 0.0, 0.0), [(0.4, 0.0, 1.3, 0.0, 0.01)]),
          ((0.2, 0.0, 0.0), [(0.4, 0.0, 1.3, 0.05, 0.01)]),
          ((0.4, 0.02, 0.1), [(0.4, 0.0, 1.3, -0.1, 0.01), (0.8, -0.3, 0.8, 0.3, 0.01)]),
          ((0.6, 0.05, 0.1), [])]
for pose, segs in frames:
    line, valid = masks(segs)
    m.update(line, valid, pose)
out['grid'], out['seen'], out['conf'] = h(m.grid), h(m.seen), h(m.conf)

# (b) planners
class Node(Frames):
    def __init__(self):
        self.map = m
        self.pose = (0.0, 0.0, 0.0)
        self.travel = 0.0
        self.path, self.path_end, self.t_point = [], 'open', None
        self.restorer = None
        self.controller = None
        self.last_observation = None
        self.params = {'restore_replace': False, 'relink_radius': 0.0, 'restore_mode': 'path',
                       'finish_min_dist': 10.0, 'v_max': 0.25, 'v_min': 0.06,
                       'a_lat': 0.25, 'a_dec': 0.3}
        self.pub = Pub()
    def has_parameter(self, n): return False
    def get_parameter(self, n):
        class P: pass
        p = P(); p.value = self.params[n]; return p
    def create_publisher(self, *a, **k): return self.pub
    def to_robot(self, x, y):
        px, py, yaw = self.pose; c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = x - px, y - py
        return (dx * c + dy * s, -dx * s + dy * c)

for name in ('judge', 'judge:noround', 'rule'):
    node = Node()
    pl = make_planner(name, node)
    rec = []
    for k in range(40):
        if k == 15:
            node.path = []
        node.pose = (0.01 * k, 0.0, 0.0)
        node.travel = 0.01 * k
        pl.replan()
        rec.append([[[round(float(a), 6), round(float(b), 6)] for a, b in node.path], node.path_end])
    out['plan:' + name] = hashlib.sha256(json.dumps(rec).encode()).hexdigest()
    out['len:' + name] = sum(len(r[0]) for r in rec)

# (d) publication parity: with HOLD_LAST_PATH_S off, fewer than 2 path points must publish
# nothing (the 0.21 bundle note claimed main built and sent an empty local path there).
pn = Node()
pl = make_planner('judge', pn)
pubrec = []
for L in (0, 1, 2, 3, 5):
    pn.pub.msgs = []
    pn.path = [(0.31 + 0.02 * i, 0.0) for i in range(L)]
    pl.publish_local_path()
    pubrec.append({'L': L, 'nmsg': len(pn.pub.msgs),
                   'msgs': [[[round(q.x, 6), round(q.y, 6), int(q.source), round(q.confidence, 6)]
                             for q in msg.points]
                            + [round(msg.target_point.x, 6), round(msg.target_point.y, 6),
                               round(msg.target_heading, 6), round(msg.speed_limit, 6),
                               int(msg.mode.value)]
                            for msg in pn.pub.msgs]})
pn.pub.msgs = []; pn.pose = None; pn.path = [(0.31, 0.0), (0.33, 0.0)]
pl.publish_local_path()
pubrec.append({'L': 'pose_none', 'nmsg': len(pn.pub.msgs), 'msgs': []})
out['publish'] = pubrec
print(json.dumps(out, sort_keys=True))
'''


def _run(src_dir, tmp):
    env = dict(os.environ, PYTHONPATH=str(src_dir))
    script = Path(tmp) / 'scenario.py'
    script.write_text(SCENARIO)
    p = subprocess.run([sys.executable, str(script)], env=env, cwd=tmp,
                       capture_output=True, text=True, timeout=300)
    assert p.returncode == 0, p.stderr[-2000:]
    return json.loads(p.stdout.strip().splitlines()[-1])


@pytest.fixture(scope='module')
def base_src(tmp_path_factory):
    try:
        p = subprocess.run(['git', 'archive', BASE, 'src/line_follower/line_follower'],
                           cwd=ROOT, capture_output=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        pytest.skip('git is not available')
    if p.returncode != 0:
        pytest.skip(f'{BASE} is not available in this repository')
    d = tmp_path_factory.mktemp('base')
    with tarfile.open(fileobj=io.BytesIO(p.stdout)) as t:
        t.extractall(d)
    return d / 'src' / 'line_follower'


def test_defaults_are_off():
    from line_follower.planning.judge import JudgePlanner
    from line_follower.line_map import LineMap
    assert JudgePlanner.USE_CONF is False
    assert JudgePlanner.REACQ_MAX_TURN_DEG is None
    assert JudgePlanner.HOLD_LAST_PATH_S is None
    lm = LineMap()
    assert lm.p_line is None and lm.nl_band is None and lm.weak_erased is None
    import inspect
    sig = inspect.signature(LineMap.__init__)
    for k in ('map_p_line', 'map_noline', 'map_noline_weak_keep'):
        assert sig.parameters[k].default is False
    src = (ROOT / 'src/line_follower/line_follower/node_core.py').read_text()
    for k in ('map_p_line', 'map_noline', 'map_noline_weak_keep'):
        assert f"declare_parameter('{k}', False)" in src


def test_off_matches_fc4063af(base_src, tmp_path):
    cur = _run(ROOT / 'src' / 'line_follower', tmp_path)
    base = _run(base_src, tmp_path)
    assert cur['grid'] == base['grid'] and cur['seen'] == base['seen'] \
        and cur['conf'] == base['conf'], 'LineMap differs with options off'
    for k in ('judge', 'judge:noround', 'rule'):
        assert cur['len:' + k] > 0, f'scenario produced no path for {k}'
        assert cur['plan:' + k] == base['plan:' + k], f'planner {k} differs from {BASE}'


def test_publish_count_matches_fc4063af(base_src, tmp_path):
    cur = _run(ROOT / 'src' / 'line_follower', tmp_path)
    base = _run(base_src, tmp_path)
    assert cur['publish'] == base['publish'], \
        f'local path publication differs from {BASE} with options off'
    for rec in cur['publish']:
        if isinstance(rec['L'], int) and rec['L'] >= 2:
            assert rec['nmsg'] == 1, f"{rec['L']} points should publish exactly one path"
        else:
            assert rec['nmsg'] == 0, f"{rec['L']} should publish nothing"
