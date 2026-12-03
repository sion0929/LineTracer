"""judge_use_conf (proposal 2.6): off-parity with 07427890 and one test per behaviour.

The OFF tests load the original judge.py / local_path.py from git 07427890 (read only) and
compare the planned path and the local path point by point on synthetic maps and on two
replayed perception logs. The ON tests use a small p_line layer drawn straight into LineMap.
"""
import copy
import importlib.util
import math
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('cv2')

from line_follower.line_map import C0, RES, LineMap  # noqa: E402
from line_follower.node_core import Frames  # noqa: E402
from line_follower.planning import local_path as lp  # noqa: E402
from line_follower.planning.judge import JudgePlanner  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
OLD = '07427890'
DEFAULTS = {'relink_radius': 0.03, 'restore_mode': 'path', 'restore_replace': False,
            'finish_min_dist': 14.0, 'v_max': 0.25, 'v_min': 0.06,
            'a_lat': 0.25, 'a_dec': 0.3}


class Ctl:
    def confirm_finish(self, path, observation):
        return None


class Node(Frames):
    def __init__(self, mapping=None, pose=(0.0, 0.0, 0.0), travel=5.0, params=None):
        self.map = mapping if mapping is not None else LineMap()
        self.pose = pose
        self.travel = travel
        self.path, self.path_end, self.t_point = [], 'open', None
        self.n_restored = 0
        self.last_observation = self.restorer = None
        self.controller = Ctl()
        self._params = dict(params or {})

    def has_parameter(self, name):
        return name in self._params

    def get_parameter(self, name):
        if name in self._params:
            return SimpleNamespace(value=self._params[name])
        if name in DEFAULTS:
            return SimpleNamespace(value=DEFAULTS[name])
        raise KeyError(name)

    def get_clock(self):
        raise RuntimeError('no clock in this test node')


def cell(x, y):
    return int(round(y / RES)) + C0, int(round(x / RES)) + C0


def draw(m, x0, y0, x1, y1, w=0.02):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / (RES / 2)) + 1
    r = int(w / 2 / RES)
    for t in np.linspace(0, 1, n):
        i, j = cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        m.grid[i - r:i + r + 1, j - r:j + r + 1] = 255


def see(m, x0, x1, y0, y1):
    i0, j0 = cell(x0, y0)
    i1, j1 = cell(x1, y1)
    m.seen[i0:i1 + 1, j0:j1 + 1] = 255


def add_p_line(m, value=255):
    m.p_line = np.zeros_like(m.grid)
    m.p_line[m.grid > 0] = value


def add_line_state(m, fn):
    """Attach the future no-line contract functions to a map instance."""
    m.line_state = fn
    m.empty_probability = lambda X, Y: 0.0


def _load_old(tmp_path, relative, name):
    try:
        proc = subprocess.run(['git', 'show', f'{OLD}:{relative}'], cwd=ROOT,
                              capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        pytest.skip('git is not available')
    if proc.returncode != 0:
        pytest.skip(f'git show {OLD}:{relative} failed')
    path = tmp_path / (name.rsplit('.', 1)[-1] + '.py')
    path.write_text(proc.stdout)
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def old_modules(tmp_path_factory):
    tmp = tmp_path_factory.mktemp('old_judge_conf')
    old_lp = _load_old(tmp, 'src/line_follower/line_follower/planning/local_path.py',
                       'line_follower.planning.local_path_old')
    old_judge = _load_old(tmp, 'src/line_follower/line_follower/planning/judge.py',
                          'line_follower.planning.judge_old')
    old_judge.lp = old_lp                  # the old judge must use the old local_path too
    return old_judge, old_lp


# ---- synthetic scenes --------------------------------------------------------------------
def scene_straight():
    m = LineMap()
    see(m, -0.2, 1.2, -0.6, 0.6)
    draw(m, 0.0, 0.0, 1.0, 0.0)
    draw(m, 0.7, 0.4, 0.7, -0.4)
    return m


def scene_bend():
    m = LineMap()
    see(m, -0.2, 1.5, -0.9, 0.9)
    draw(m, 0.0, 0.0, 0.5, 0.0)
    draw(m, 0.5, 0.0, 0.5, -0.6)
    return m


def scene_hole():
    m = LineMap()
    see(m, -0.2, 1.2, -0.6, 0.6)
    draw(m, 0.0, 0.0, 0.45, 0.0)
    draw(m, 0.60, 0.0, 1.1, 0.0)
    i, j = cell(0.0, 0.0)
    m.seen[i - 6:i + 7, j:cell(0.55, 0)[1]] = 0
    return m


def scene_p_line():
    m = scene_straight()
    add_p_line(m)
    return m


SCENES = [scene_straight, scene_bend, scene_hole, scene_p_line]


def _plan(planner_cls, mapping, steps, params=None):
    node = Node(copy.deepcopy(mapping), travel=2.0, params=params)
    planner = planner_cls(node)
    out = []
    for k in range(steps):
        node.pose = (0.02 * k, 0.0, 0.0)
        node.travel = 2.0 + 0.02 * k
        planner.replan()
        out.append(([tuple(map(float, q)) for q in node.path],
                    [tuple(map(float, q)) for q in (planner.last_local or {}).get('points', [])]))
    return out


@pytest.mark.parametrize('scene', SCENES)
def test_off_is_identical_to_07427890_synthetic(scene, old_modules):
    old_judge, _ = old_modules
    mapping = scene()
    new = _plan(JudgePlanner, mapping, 6, {} if scene is not scene_p_line else {'judge_use_conf': False})
    old = _plan(old_judge.JudgePlanner, mapping, 6, {})
    assert new == old


def test_absent_and_false_are_the_same():
    mapping = scene_hole()
    absent = _plan(JudgePlanner, mapping, 8)
    false = _plan(JudgePlanner, mapping, 8, {'judge_use_conf': False})
    assert absent == false


# ---- ON: (라) freeze guard ---------------------------------------------------------------
def test_freeze_guard_drops_a_start_behind_the_robot():
    node = Node(LineMap(), pose=(0.0, 0.0, 0.0), travel=1.0,
                params={'judge_use_conf': True, 'judge.conf_cone': False,
                        'judge.conf_branch': False, 'judge.conf_bridge': False,
                        'judge.conf_local': False})
    node.path = [(-0.12, 0.0), (0.02, 0.0), (0.10, 0.0), (0.20, 0.0)]
    j = JudgePlanner(node)
    j._freeze_guard_pre()
    assert node.path[0][0] >= j.FREEZE_BEHIND
    assert j.n_conf_freeze == 1


def test_freeze_guard_unfreezes_a_path_that_stays_same_while_driving():
    """2.5's PP_official_r3: the bridged path did not move while the robot drove. OFF keeps
    it; ON drops the memory lock after FREEZE_MAX_TRAVEL and replans from the robot."""
    mapping = LineMap()
    on = Node(mapping, pose=(0.0, 0.0, 0.0), travel=1.0,
              params={'judge_use_conf': True, 'judge.conf_cone': False,
                      'judge.conf_branch': False, 'judge.conf_bridge': False,
                      'judge.conf_local': False})
    off = Node(copy.deepcopy(mapping), pose=(0.0, 0.0, 0.0), travel=1.0)
    frozen = [(0.20 + 0.02 * k, 0.0) for k in range(40)]
    for n in (on, off):
        n.path, n.path_end = list(frozen), 'open'
        n.judge = JudgePlanner(n)
    assert off.judge.USE_CONF is False
    for k in range(4):
        on.travel = off.travel = 1.0 + 0.20 * k
        on.judge.replan()
        off.judge.replan()
    assert off.path == frozen                    # OFF (original judge) stays frozen
    assert on.path != frozen and on.judge.n_conf_freeze >= 1


# ---- ON: (가) cone search ----------------------------------------------------------------
def _cone_map():
    m = LineMap()
    see(m, -0.1, 0.32, -0.10, 0.10)              # the short line the path already follows
    draw(m, 0.0, 0.0, 0.30, 0.0)
    see(m, 0.40, 1.0, 0.00, 0.10)                # the next line, 5 cm aside
    draw(m, 0.42, 0.05, 1.0, 0.05)
    add_p_line(m)
    return m


def _conf_params(**kw):
    p = {'judge_use_conf': True, 'judge.conf_freeze': False, 'judge.conf_cone': False,
         'judge.conf_branch': False, 'judge.conf_bridge': False, 'judge.conf_local': False}
    p.update(kw)
    return p


def test_cone_finds_a_line_just_off_the_end_heading():
    node = Node(_cone_map(), pose=(0.0, 0.0, 0.0), params=_conf_params(**{'judge.conf_cone': True}))
    node.path = [(0.02 * k, 0.0) for k in range(16)]     # ends at 0.30 m, 0.30 m long
    node.path_end = 'open'
    j = JudgePlanner(node)
    n0 = len(node.path)
    assert j._conf_cone()
    assert j.n_conf_cone == 1 and len(node.path) > n0
    assert node.path[-1][0] > 0.5
    assert abs(node.path[-1][1] - 0.05) < 0.03


def test_cone_is_skipped_without_the_p_line_layer():
    m = _cone_map()
    m.p_line = None
    node = Node(m, pose=(0.0, 0.0, 0.0), params=_conf_params(**{'judge.conf_cone': True}))
    node.path = [(0.02 * k, 0.0) for k in range(16)]
    node.path_end = 'open'
    j = JudgePlanner(node)
    assert not j._conf_cone() and j.n_conf_cone == 0


# ---- ON: (다) branch choice --------------------------------------------------------------
def _crossing(low_straight):
    m = LineMap()
    see(m, -0.2, 1.2, -0.6, 0.6)
    draw(m, 0.0, 0.0, 1.0, 0.0)
    draw(m, 0.4, 0.45, 0.4, -0.45)
    add_p_line(m)
    r = lambda y: int(round(y / RES)) + C0
    c = lambda x: int(round(x / RES)) + C0
    if low_straight:
        m.p_line[r(-0.02):r(0.02) + 1, c(0.43):c(1.0) + 1] = 50      # straight arm doubtful
    else:
        m.p_line[r(-0.42):r(-0.02) + 1, c(0.4) - 1:c(0.4) + 2] = 50  # turn branch doubtful
    return m


def _crossing_path():
    return ([(0.02 * k, 0.0) for k in range(16)]
            + [(0.4, -0.02 * k) for k in range(1, 20)])


def test_branch_keeps_the_current_turn_when_it_is_clearly_better():
    node = Node(_crossing(True), pose=(0.0, 0.0, 0.0),
                params=_conf_params(**{'judge.conf_branch': True}))
    node.path = _crossing_path()
    j = JudgePlanner(node)
    assert j.straight_through(node.path) is False
    assert j.n_conf_branch >= 1


def test_branch_still_takes_the_better_straight_arm():
    node = Node(_crossing(False), pose=(0.0, 0.0, 0.0),
                params=_conf_params(**{'judge.conf_branch': True}))
    node.path = _crossing_path()
    j = JudgePlanner(node)
    assert j.straight_through(node.path) is True


# ---- ON: (나) hole / unseen bridge -------------------------------------------------------
def _bridge_map(gap_seen):
    m = LineMap()
    see(m, -0.1, 0.30, -0.08, 0.08)
    draw(m, 0.0, 0.0, 0.30, 0.0)
    see(m, 0.45, 1.0, -0.08, 0.08)
    draw(m, 0.45, 0.0, 1.0, 0.0)
    if gap_seen:
        see(m, 0.30, 0.45, -0.08, 0.08)           # the hole was looked at: seen-empty
    add_p_line(m)
    return m


def _bridge_path():
    return [(0.02 * k, 0.0) for k in range(16)]


def test_bridge_crosses_unseen_ground_between_two_line_ends():
    node = Node(_bridge_map(False), pose=(0.0, 0.0, 0.0),
                params=_conf_params(**{'judge.conf_bridge': True}))
    node.path = _bridge_path()
    node.path_end = 'open'
    j = JudgePlanner(node)
    assert j._conf_bridge()
    assert j.n_conf_bridge == 1 and node.path[-1][0] > 0.8


def test_bridge_does_not_cross_seen_empty_ground():
    node = Node(_bridge_map(True), pose=(0.0, 0.0, 0.0),
                params=_conf_params(**{'judge.conf_bridge': True}))
    node.path = _bridge_path()
    node.path_end = 'open'
    j = JudgePlanner(node)
    assert not j._conf_bridge() and j.n_conf_bridge == 0


def test_bridge_does_not_cross_a_sure_empty_cell():
    m = _bridge_map(False)

    def state(X, Y):
        return -1.0 if 0.32 <= X <= 0.43 else (1.0 if m.grid[cell(X, Y)] > 0 else 0.0)

    add_line_state(m, state)
    node = Node(m, pose=(0.0, 0.0, 0.0), params=_conf_params(**{'judge.conf_bridge': True}))
    node.path = _bridge_path()
    node.path_end = 'open'
    j = JudgePlanner(node)
    assert not j._conf_bridge() and j.n_conf_bridge == 0


# ---- ON: local path confidence -----------------------------------------------------------
def test_local_path_confidence_comes_from_the_layers():
    m = LineMap()
    see(m, -0.2, 1.0, -0.3, 0.3)
    draw(m, 0.0, 0.0, 1.0, 0.0)
    add_p_line(m, 255)
    # mark 0.30-0.45 m as seen and empty (no line)
    m.grid[cell(0.0, -0.02)[0]:cell(0.0, 0.02)[0] + 1, cell(0.30, 0.0)[1]:cell(0.45, 0.0)[1] + 1] = 0
    # and 0.49-0.51 m, 0.04-0.06 m as not seen yet
    m.seen[cell(0.0, 0.04)[0]:cell(0.0, 0.06)[0] + 1, cell(0.49, 0.0)[1]:cell(0.51, 0.0)[1] + 1] = 0
    node = Node(m, pose=(0.0, 0.0, 0.0), params=_conf_params(**{'judge.conf_local': True}))
    node.path = [(0.10, 0.0), (0.20, 0.0), (0.35, 0.0), (0.50, 0.05)]
    node.path_end = 'len'
    j = JudgePlanner(node)
    j.publish_local_path()
    conf = [q[3] for q in j.last_local['points']]
    assert conf[0] == pytest.approx(1.0)
    assert conf[1] == pytest.approx(1.0)
    assert conf[2] == 0.0                       # seen-empty ground
    assert conf[3] == pytest.approx(0.1)        # unseen guess


# ---- OFF parity on replayed logs ---------------------------------------------------------
def _replay(planner_cls, run, frames=200):
    sys.path.insert(0, str(ROOT / 'experiments' / 'eval'))
    sys.path.insert(0, str(ROOT / 'experiments' / 'isaac'))
    sys.path.insert(0, str(ROOT / 'experiments' / 'planning'))
    import json
    from offline_eval import set_grid_env
    from direct_follower_client import HostNode, load_parameter_files, make_map
    from line_follower import node_core
    from line_follower.perception.log import load
    from line_follower.planning import make_planner
    from line_follower.control.rule import RuleController
    from line_follower.split.codec import SLOPE_NAMES

    run = ROOT / run
    if not (run / 'perception_log' / 'meta.json').is_file():
        pytest.skip(f'run not available: {run}')
    set_grid_env(json.loads((run / 'perception_log' / 'meta.json').read_text()))
    params = load_parameter_files([ROOT / 'src/line_follower/config/rule.yaml',
                                   ROOT / 'src/line_follower/config/competition.yaml'])
    params['judge_use_conf'] = False
    h = HostNode(params, 'planning_node')
    node_core.declare_follower_parameters(h)
    h.init_pose_state()
    h.init_control_state()
    h.path, h.path_end, h.t_point = [], 'open', None
    h.last_observation = h.restorer = None
    h.controller = RuleController(h)
    h.planner = planner_cls(h)
    h.map = make_map(h, 'follower_node')
    meta, d = load(run / 'perception_log')
    out = []
    n = 0
    for i in np.nonzero(d['used'])[0]:
        ts = float(d['t'][i])
        pose = tuple(float(v) for v in d['pose'][i])
        if not all(map(math.isfinite, (*pose, ts))):
            continue
        pitch = float(d['imu_pitch'][i])
        pitch = pitch if math.isfinite(pitch) else 0.0
        elev = float(d['elev'][i])
        slope = SLOPE_NAMES.get(int(d['slope'][i]), 'flat')
        h.slope_state = slope
        h.pose, h.travel, h.pitch_f = pose, float(d['travel'][i]), pitch
        h.set_stamp(round(ts * 1e9))
        h.map.update(d['line'][i].astype(np.uint8) * 255, d['valid'][i].astype(np.uint8) * 255,
                     pose, add_only=(np.uint8(d['add_only'][i]) * 255) if 'add_only' in d else None,
                     far_mask=d['far'][i], slope=slope, elev=elev if math.isfinite(elev) else 0.0)
        if h.path:
            h.planner.prune()
        h.planner.replan()
        out.append(([tuple(map(float, q)) for q in h.path],
                    [tuple(map(float, q)) for q in (h.planner.last_local or {}).get('points', [])]))
        n += 1
        if n >= frames:
            break
    return out


@pytest.mark.parametrize('run', [
    'experiments/j_conf8/runs_integ/PP_hillv_0016_r1',
    'experiments/j_conf8/runs_integ/PP_official_r3',
])
def test_off_is_identical_to_07427890_on_replayed_logs(run, old_modules):
    old_judge, _ = old_modules
    import line_follower.planning.local_path as cur_lp
    old_judge.lp = cur_lp                      # current local_path is unchanged when OFF
    new = _replay(JudgePlanner, run)
    old = _replay(old_judge.JudgePlanner, run)
    assert new == old, run
