from importlib import util
from pathlib import Path

import pytest

spec = util.spec_from_file_location('cpp_control', Path(__file__).with_name('cpp_control.py'))
cpp_control = util.module_from_spec(spec)
spec.loader.exec_module(cpp_control)


def write(tmp_path, name, text):
    path = tmp_path / name
    path.write_text(text)
    return str(path)


def test_control_external_follows_the_files_then_the_overrides(tmp_path, monkeypatch):
    rule = write(tmp_path, 'rule.yaml', 'follower_node:\n  ros__parameters:\n    planner: rule\n')
    cpp = write(tmp_path, 'local_cpp.yaml', 'follower_node:\n  ros__parameters:\n    control_external: true\n')
    monkeypatch.setenv('LF_PARAMS', rule)
    files = cpp_control.param_files(['--params-file', cpp], 'unused.yaml')
    assert files == [rule, cpp]
    assert cpp_control.control_external([rule], []) is False
    assert cpp_control.control_external(files, []) is True
    assert cpp_control.control_external(files, ['-p', 'follower_node:control_external:=false']) is False
    assert cpp_control.control_external([str(tmp_path / 'missing.yaml')], []) is False


def test_cpp_args_take_the_files_and_the_overrides_file_last(tmp_path):
    extra = ['--params-file', 'b.yaml', '-p', 'follower_node:planner:=judge',
             '-p', 'local_path_controller:yaw_acc_max:=2.0']
    assert cpp_control.cpp_args(['a.yaml', 'b.yaml'], extra, 'ov.yaml') == [
        '--ros-args', '--params-file', 'a.yaml', '--params-file', 'b.yaml', '--params-file', 'ov.yaml',
        '-p', 'use_sim_time:=true']
    assert cpp_control.cpp_args(['a.yaml'], extra) == [
        '--ros-args', '--params-file', 'a.yaml', '-p', 'use_sim_time:=true']


def test_overrides_yaml_types_bool_float_and_integer_values(tmp_path):
    extra = ['-p', 'follower_node:planner:=judge',
             '-p', 'local_path_controller:corner_ld_shrink:=true',
             '--param', 'local_path_controller:corner_approach_v:=0.10',
             '-p', 'local_path_controller:lookahead_min:=1',
             '-p', 'local_path_controller:flag:=False']
    assert cpp_control.controller_overrides(extra) == {
        'corner_ld_shrink': True, 'corner_approach_v': 0.1, 'lookahead_min': 1.0, 'flag': False}
    path = cpp_control.write_overrides(cpp_control.controller_overrides(extra), str(tmp_path))
    text = Path(path).read_text()
    assert text == ('local_path_controller:\n  ros__parameters:\n    corner_ld_shrink: true\n'
                    '    corner_approach_v: 0.1\n    lookahead_min: 1.0\n    flag: false\n')
    assert cpp_control.controller_overrides(['-p', 'follower_node:x:=1']) == {}


def test_overrides_file_is_the_last_params_file_and_removed_on_stop(tmp_path, monkeypatch):
    exe = tmp_path / 'argdump'
    exe.write_text('#!/usr/bin/env python3\nimport sys, time\n'
                   f'open({str(tmp_path / "args.txt")!r}, "w").write("\\n".join(sys.argv[1:]))\n'
                   'time.sleep(60)\n')
    exe.chmod(0o755)
    monkeypatch.setenv('LF_CPP_EXE', str(exe))
    monkeypatch.setenv('LF_PARAMS', write(tmp_path, 'ext.yaml', EXT))
    import time
    ctrl = cpp_control.CppController(['-p', 'local_path_controller:corner_ld_shrink:=true'], 'unused.yaml')
    for _ in range(100):
        if (tmp_path / 'args.txt').exists() and (tmp_path / 'args.txt').read_text():
            break
        time.sleep(0.05)
    args = (tmp_path / 'args.txt').read_text().split('\n')
    assert '-p' not in [a for a in args if a.startswith('corner')] and 'corner_ld_shrink:=true' not in args
    last = len(args) - 1 - args[::-1].index('--params-file')
    ov = args[last + 1]
    assert 'corner_ld_shrink: true' in Path(ov).read_text()
    ctrl.stop()
    assert not Path(ov).exists()
    ctrl.stop()
    Path(ov).unlink(missing_ok=True)


def test_no_process_without_control_external(tmp_path, monkeypatch):
    monkeypatch.setenv('LF_PARAMS', write(tmp_path, 'rule.yaml', 'follower_node:\n  ros__parameters:\n    planner: judge\n'))
    ctrl = cpp_control.CppController([], 'unused.yaml')
    assert ctrl.proc is None
    ctrl.stop()


STUB = '#!/usr/bin/env python3\nimport time\nwhile True:\n    time.sleep(0.1)\n'
EXT = 'follower_node:\n  ros__parameters:\n    control_external: true\n'


def stub_env(tmp_path, monkeypatch):
    exe = tmp_path / 'stub_controller'
    exe.write_text(STUB)
    exe.chmod(0o755)
    monkeypatch.setenv('LF_CPP_EXE', str(exe))
    monkeypatch.setenv('LF_PARAMS', write(tmp_path, 'ext.yaml', EXT))
    return exe


def alive(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
    except OSError:
        return False


def test_stop_ends_the_child_and_is_idempotent(tmp_path, monkeypatch):
    stub_env(tmp_path, monkeypatch)
    ctrl = cpp_control.CppController([], 'unused.yaml')
    assert ctrl.proc is not None and ctrl.proc.poll() is None
    ctrl.stop()
    assert ctrl.proc.poll() is not None
    ctrl.stop()


def test_child_dies_with_its_parent(tmp_path, monkeypatch):
    import subprocess, sys, time
    stub_env(tmp_path, monkeypatch)
    pidfile = tmp_path / 'child.pid'
    code = ('import sys\nfrom importlib import util\n'
            f'spec = util.spec_from_file_location("cc", {str(Path(cpp_control.__file__))!r})\n'
            'm = util.module_from_spec(spec); spec.loader.exec_module(m)\n'
            f'c = m.CppController([], "x")\nopen({str(pidfile)!r}, "w").write(str(c.proc.pid))\n'
            'import time\ntime.sleep(60)\n')
    parent = subprocess.Popen([sys.executable, '-c', code])
    for _ in range(100):
        if pidfile.exists() and pidfile.read_text():
            break
        time.sleep(0.05)
    child = int(pidfile.read_text())
    assert alive(child)
    parent.kill()
    parent.wait()
    for _ in range(40):
        if not alive(child):
            break
        time.sleep(0.05)
    assert not alive(child)


def _have_installed_binary():
    try:
        return Path(cpp_control.executable()).exists()
    except Exception:
        return False


@pytest.mark.skipif(not _have_installed_binary(), reason='ament_index_python / installed local_path_controller not available')
def test_real_node_takes_the_profile_overrides(tmp_path, monkeypatch):
    import subprocess, time
    monkeypatch.setenv('ROS_DOMAIN_ID', '77')
    monkeypatch.setenv('LF_PARAMS', '/ws/src/line_follower/config/follower.yaml')   # as run_user.py: base file first
    ctrl = cpp_control.CppController(
        ['--params-file', '/ws/src/line_follower/config/local_cpp.yaml',
         '-p', 'local_path_controller:corner_approach_v:=0.10',
         '-p', 'local_path_controller:corner_ld_shrink:=true'], 'unused.yaml')
    try:
        assert ctrl.proc is not None

        def get(name):
            for _ in range(40):
                r = subprocess.run(['ros2', 'param', 'get', '/local_path_controller', name],
                                   capture_output=True, text=True, timeout=20)
                if r.returncode == 0:
                    return r.stdout
                time.sleep(0.5)
            raise AssertionError(r.stdout + r.stderr)
        assert 'Double value is: 0.1' in get('corner_approach_v')
        assert 'Boolean value is: True' in get('corner_ld_shrink')
    finally:
        ctrl.stop()
