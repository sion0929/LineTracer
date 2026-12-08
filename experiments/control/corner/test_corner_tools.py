"""Synthetic checks for the corner tools (no bag needed; ROS sourced for geometry_msgs).

  source /opt/ros/jazzy/setup.bash && python3 -m pytest -q experiments/control/corner/test_corner_tools.py
"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
pytest.importorskip('geometry_msgs.msg')

from ctrl_host import MockNode, P6_04_OVERLAYS, load_overlays  # noqa: E402
from sim import Sim, SimCfg, metrics  # noqa: E402


def l_track(leg=1.6):
    a = np.c_[np.arange(0.0, leg, 0.01), np.zeros(int(round(leg / 0.01)))]
    b = np.c_[np.full(int(round(leg / 0.01)), leg), -np.arange(0.0, leg, 0.01)]
    return np.r_[a, b]


def test_p6_04_overlays_give_the_run_settings():
    n = MockNode(P6_04_OVERLAYS, {'start_hold_s': 0.0})
    assert n.params['a_lat'].value == 0.05
    assert n.params['v_max'].value == 0.26
    assert n.params['wheel_limit'].value == 0.26
    assert n.params['vertex_turn'].value == 'off'
    assert type(n.cmd_pub).__name__ == 'WheelLimitedPublisher'


@pytest.mark.parametrize('name,keys', [
    ('overlay_corner_fast_1_alat010.yaml', {'a_lat': 0.10}),
    ('overlay_corner_fast_2_alat012_seg.yaml', {'a_lat': 0.12, 'speed_law': 'seg'}),
    ('overlay_corner_pivot.yaml', {'vertex_turn': 'pivot', 'vertex_stop_off': -0.04, 'a_lat': 0.15}),
])
def test_corner_overlays(name, keys):
    p = load_overlays(P6_04_OVERLAYS + [name])
    for k, v in keys.items():
        assert p[k] == v
        assert type(p[k]) is type(v)          # a double parameter must stay a float in yaml


@pytest.mark.parametrize('override', [{}, {'a_lat': 0.12, 'speed_law': 'seg'},
                                      {'vertex_turn': 'pivot', 'vertex_w': 1.8, 'vertex_stop_off': -0.04}])
def test_sim_finishes_an_l_track(override):
    gt = l_track()
    cfg = SimCfg(t_max=90.0)
    cfg.percep.mode = 'gt'
    cfg.percep.t_min_travel = 2.0
    sim = Sim(gt, finish_s=3.05, override=override, cfg=cfg)
    out = sim.run()
    m = metrics(out, sim.ref.L, s_end=3.05)
    assert m['status'] == 'finish', out['log'][-5:]
    assert m['lat_max'] < 8.0


def test_faster_corner_settings_are_faster_on_the_l_track():
    gt = l_track()
    laps = []
    for ov in ({}, {'a_lat': 0.12, 'speed_law': 'seg'}):
        cfg = SimCfg(t_max=90.0)
        cfg.percep.mode = 'gt'
        cfg.percep.t_min_travel = 2.0
        sim = Sim(gt, finish_s=3.05, override=ov, cfg=cfg)
        laps.append(metrics(sim.run(), sim.ref.L, s_end=3.05)['lap'])
    assert laps[1] < laps[0]
