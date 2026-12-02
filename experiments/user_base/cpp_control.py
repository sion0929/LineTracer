"""DEV ONLY (bench): run the C++ local_path_controller next to a follower in control_external mode.

Used by run_user.py and experiments/oracle/run_oracle_local.py. The C++ node gets the same params
files as follower_node (LF_PARAMS, then every --params-file of the bench profile), use_sim_time and
the profile's '-p local_path_controller:<name>:=<value>' overrides. It starts only when
control_external is true as follower_node will see it (params files in order, then -p overrides).
"""
import atexit
import os
import subprocess

import yaml


def param_files(extra, default):
    """LF_PARAMS (or `default`), then every --params-file of the profile args, in order."""
    return [os.environ.get('LF_PARAMS', default)] + \
        [extra[i + 1] for i, a in enumerate(extra[:-1]) if a == '--params-file']


def control_external(files, extra):
    """control_external as follower_node will see it: params files in order, then -p overrides."""
    value = False
    for path in files:
        try:
            with open(path) as f:
                data = yaml.safe_load(f) or {}
        except OSError:
            continue
        for key in ('/**', 'follower_node', '/follower_node'):
            section = (data.get(key) or {}).get('ros__parameters', {}) or {}
            if 'control_external' in section:
                value = bool(section['control_external'])
    for i, a in enumerate(extra[:-1]):
        if a in ('-p', '--param') and extra[i + 1].startswith('follower_node:control_external:='):
            value = extra[i + 1].rsplit(':=', 1)[1].lower() == 'true'
    return value


def cpp_args(files, extra):
    """The C++ node gets the same params files; '-p local_path_controller:name:=v' goes to it."""
    out = ['--ros-args']
    for path in files:
        out += ['--params-file', path]
    out += ['-p', 'use_sim_time:=true']
    for i, a in enumerate(extra[:-1]):
        if a in ('-p', '--param') and extra[i + 1].startswith('local_path_controller:'):
            out += ['-p', extra[i + 1].split(':', 1)[1]]
    return out


class CppController:
    """The C++ node process (proc None when control_external is off). stop() may be called twice."""

    def __init__(self, extra, default_params):
        files = param_files(extra, default_params)
        self.proc = None
        if control_external(files, extra):
            self.proc = subprocess.Popen(
                ['ros2', 'run', 'line_follower_control', 'local_path_controller', *cpp_args(files, extra)])
        atexit.register(self.stop)

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
