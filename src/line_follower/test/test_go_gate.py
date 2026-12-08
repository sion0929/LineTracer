"""Start gate (robot.launch wait_go:=true, split/go_gate.py): READY check, launch wiring, control hold.

Built, not run: the launch description is evaluated without starting processes (as in
test_robot_launch_system_opts.py), and the control tick is driven on a stand-in node.
"""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

from line_follower.split.go_ready import GateConfig, GateState, not_ready, path_length

PKG = Path(__file__).resolve().parents[1]
NOW = 100.0


def fresh_state(**kw):
    seen = {k: NOW - 0.1 for k in ('/camera/image_raw', '/odom', '/imu', '/lf/pose', '/lf/path')}
    st = GateState(t_up=NOW - 10.0, seen=seen, still_imu=80, path_m=0.6, control_up=True)
    for k, v in kw.items():
        setattr(st, k, v)
    return st


def test_ready_when_everything_is_there():
    assert not_ready(fresh_state(), GateConfig(rest_pitch_auto=True), NOW) == []


def test_each_missing_piece_blocks_go():
    cfg = GateConfig(rest_pitch_auto=True)
    assert any('시작 대기' in w for w in not_ready(fresh_state(t_up=NOW - 0.5), cfg, NOW))
    st = fresh_state()
    st.seen['/camera/image_raw'] = NOW - 3.0
    assert any('카메라' in w for w in not_ready(st, cfg, NOW))
    assert any('control_node' in w for w in not_ready(fresh_state(control_up=False), cfg, NOW))
    assert any('선이 안 보임' in w for w in not_ready(fresh_state(path_m=0.05), cfg, NOW))
    st = fresh_state()
    del st.seen['/lf/path']
    assert any('선이 안 보임' in w for w in not_ready(st, cfg, NOW))
    assert any('IMU' in w for w in not_ready(fresh_state(still_imu=10), cfg, NOW))


def test_imu_count_only_with_rest_pitch_auto_and_only_before_the_first_go():
    assert not_ready(fresh_state(still_imu=0), GateConfig(rest_pitch_auto=False), NOW) == []
    assert not_ready(fresh_state(still_imu=0, went=True), GateConfig(rest_pitch_auto=True), NOW) == []


def test_path_length():
    assert path_length([(0, 0), (0.3, 0.4), (0.3, 1.4)]) == pytest.approx(1.5)
    assert path_length([(1, 1)]) == 0.0


# ---- launch wiring ----------------------------------------------------------
def _launch(monkeypatch, tmp_path, **args):
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, TimerAction
    from launch_ros.actions import Node
    import ament_index_python.packages as aip
    monkeypatch.setattr(aip, 'get_package_share_directory',
                        lambda name: str(PKG) if name == 'line_follower' else (_ for _ in ()).throw(
                            aip.PackageNotFoundError(name)))
    monkeypatch.setenv('TMPDIR', str(tmp_path))
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    spec = importlib.util.spec_from_file_location('robot_launch', PKG / 'launch' / 'robot.launch.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctx = LaunchContext()
    for e in mod.generate_launch_description().entities:
        if isinstance(e, DeclareLaunchArgument):
            ctx.launch_configurations[e.name] = args.get(e.name, e.default_value[0].text if e.default_value else '')
    out = {}
    for a in mod._nodes(ctx):
        if isinstance(a, TimerAction):
            period = a.period if isinstance(a.period, (int, float)) else float(''.join(s.perform(ctx) for s in a.period))
            for n in a.actions:
                if isinstance(n, Node):
                    out[n.node_executable] = (period, n)
    return out


def _dict_params(node):
    merged = {}
    for p in node._Node__parameters:
        if isinstance(p, dict):
            merged.update({(k if isinstance(k, str) else ''.join(s.text for s in k)): v for k, v in p.items()})
    return merged


def test_wait_go_starts_everything_early_and_gates_control(monkeypatch, tmp_path):
    out = _launch(monkeypatch, tmp_path, mode='split', wait_go='true', camera='false', base='false')
    assert {'perception_node', 'map_node', 'planning_node', 'control_node', 'go_gate'} <= set(out)
    for n in ('planning_node', 'control_node', 'go_gate'):
        assert out[n][0] == pytest.approx(2.0), n            # start_delay, not start_after
    ctl = _dict_params(out['control_node'][1])
    assert str(ctl.get('start_signal')) == 'True'
    assert 'start_signal' not in _dict_params(out['planning_node'][1])


def test_default_split_keeps_rule_r3(monkeypatch, tmp_path):
    out = _launch(monkeypatch, tmp_path, mode='split', camera='false', base='false')
    assert 'go_gate' not in out
    assert out['control_node'][0] == pytest.approx(20.0)
    assert 'start_signal' not in _dict_params(out['control_node'][1])


def test_wait_go_refuses_single_mode(monkeypatch, tmp_path):
    with pytest.raises(RuntimeError, match='mode:=split'):
        _launch(monkeypatch, tmp_path, mode='single', wait_go='true', camera='false', base='false')


# ---- control tick holds until GO --------------------------------------------
def test_control_holds_zero_until_go():
    geometry = pytest.importorskip('geometry_msgs.msg')
    from line_follower.node_core import ControlLoop

    sent = []

    class Host(ControlLoop):
        def get_parameter(self, name):
            return SimpleNamespace(value={'control_external': False}.get(name, 0.0))

        def get_logger(self):
            return SimpleNamespace(info=lambda *_: None)

    h = Host()
    h.pose, h.done, h.drive_ok, h.last_t, h.controller = (0.0, 0.0, 0.0), False, False, None, None
    h.cmd_pub = SimpleNamespace(publish=sent.append)
    h.control()
    assert len(sent) == 1 and isinstance(sent[0], geometry.Twist)
    assert sent[0].linear.x == 0.0 and sent[0].angular.z == 0.0
    h.on_drive(SimpleNamespace(data=True))
    assert h.drive_ok is True
    h.on_drive(SimpleNamespace(data=False))
    assert h.drive_ok is False
