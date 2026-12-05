"""robot.launch.py system options (system part, 2026-12-06): built, not run.

The launch description is evaluated with a LaunchContext and get_package_share_directory pointed at
this source tree; no process is started. Checks that the defaults keep the old node set and that
camera_respawn / camera_acquire_wait_ns / cv_threads / heavy_nice change only what they say.
"""
import importlib.util
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
launch = pytest.importorskip('launch')
pytest.importorskip('launch_ros')
from launch import LaunchContext  # noqa: E402
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, TimerAction  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def load(monkeypatch, tmp_path):
    import ament_index_python.packages as aip
    monkeypatch.setattr(aip, 'get_package_share_directory',
                        lambda name: str(PKG) if name == 'line_follower' else (_ for _ in ()).throw(
                            aip.PackageNotFoundError(name)))
    monkeypatch.setenv('TMPDIR', str(tmp_path))
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    spec = importlib.util.spec_from_file_location('robot_launch', PKG / 'launch' / 'robot.launch.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build(mod, **args):
    ld = mod.generate_launch_description()
    ctx = LaunchContext()
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            ctx.launch_configurations[e.name] = args.get(e.name, e.default_value[0].text if e.default_value else '')
    out = mod._nodes(ctx)
    flat = []
    for a in out:
        flat.extend(a.actions if isinstance(a, TimerAction) else [a])
    return flat


def nodes(actions):
    return {n.node_executable: n for n in actions if isinstance(n, Node)}


def prefix(node):
    ctx = LaunchContext()
    ctx.launch_configurations['launch-prefix'] = ''     # the default prefix is $(launch-prefix)
    return ''.join(s.perform(ctx) for s in node.process_description.prefix).strip()


def env(actions):
    return {a.name[0].text: a.value[0].text for a in actions if isinstance(a, SetEnvironmentVariable)}


def test_defaults(monkeypatch, tmp_path):
    mod = load(monkeypatch, tmp_path)
    acts = build(mod, mode='split', base='false')
    ns = nodes(acts)
    assert set(ns) >= {'csi_camera', 'perception_node', 'map_node', 'planning_node', 'control_node'}
    cam = ns['csi_camera']
    assert cam._ExecuteLocal__respawn is True
    assert cam._ExecuteLocal__respawn_delay == 2.0 and cam._ExecuteLocal__respawn_max_retries == 10
    assert 'LF_CV_THREADS' not in env(acts)
    for n in ('perception_node', 'map_node', 'planning_node', 'control_node'):
        assert prefix(ns[n]) == ''


def test_options(monkeypatch, tmp_path):
    mod = load(monkeypatch, tmp_path)
    acts = build(mod, mode='split', base='false', camera_respawn='false', cv_threads='3', heavy_nice='5',
                 camera_acquire_wait_ns='1000000000', camera_respawn_max='-1')
    ns = nodes(acts)
    assert ns['csi_camera']._ExecuteLocal__respawn is False
    assert ns['csi_camera']._ExecuteLocal__respawn_max_retries == -1
    assert env(acts)['LF_CV_THREADS'] == '3'
    for n in ('perception_node', 'map_node', 'planning_node'):
        assert prefix(ns[n]) == 'nice -n 5'
    assert prefix(ns['control_node']) == ''
    cam_params = [p for p in ns['csi_camera']._Node__parameters if isinstance(p, dict)][0]
    ctx = LaunchContext()
    vals = {''.join(x.perform(ctx) for x in k): v for k, v in cam_params.items()}
    assert vals['acquire_wait_ns'] == 1000000000
    assert mod.__doc__ and 'camera_acquire_wait_ns' in mod.__doc__


class _Ev:
    def __init__(self, rc):
        self.returncode = rc


class _Ctx:
    def __init__(self, shutdown=False):
        self.is_shutdown = shutdown


def _msg(actions):
    return ''.join(s.text for s in actions[0].msg)


def test_camera_exit_log(monkeypatch, tmp_path):
    """One line per exit (rc 0 too), a 'used up' line after the budget, nothing during shutdown."""
    mod = load(monkeypatch, tmp_path)
    on_exit = mod._camera_exit_log(2)
    assert on_exit(_Ev(0), _Ctx(shutdown=True)) is None          # launch shutting down: not counted
    m1 = _msg(on_exit(_Ev(0), _Ctx()))
    assert 'rc 0' in m1 and 'respawn 1/2' in m1
    assert 'respawn 2/2' in _msg(on_exit(_Ev(-9), _Ctx()))
    m3 = _msg(on_exit(_Ev(1), _Ctx()))
    assert 'used up' in m3 and 'NO CAMERA' in m3
    assert 'no limit' in _msg(mod._camera_exit_log(-1)(_Ev(0), _Ctx()))


def test_camera_exit_log_wired(monkeypatch, tmp_path):
    mod = load(monkeypatch, tmp_path)
    cam = nodes(build(mod, mode='split', base='false'))['csi_camera']
    assert cam._ExecuteLocal__on_exit is not None
    cam_off = nodes(build(mod, mode='split', base='false', camera_respawn='false'))['csi_camera']
    assert cam_off._ExecuteLocal__on_exit is None
