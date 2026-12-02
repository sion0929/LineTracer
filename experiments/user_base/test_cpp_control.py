from importlib import util
from pathlib import Path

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


def test_cpp_args_take_the_files_and_only_the_controller_overrides(tmp_path):
    extra = ['--params-file', 'b.yaml', '-p', 'follower_node:planner:=judge',
             '-p', 'local_path_controller:yaw_acc_max:=2.0']
    assert cpp_control.cpp_args(['a.yaml', 'b.yaml'], extra) == [
        '--ros-args', '--params-file', 'a.yaml', '--params-file', 'b.yaml', '-p', 'use_sim_time:=true',
        '-p', 'yaw_acc_max:=2.0']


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
