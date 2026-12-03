"""DEV ONLY (bench): run the C++ local_path_controller next to a follower in control_external mode.

Used by run_user.py and experiments/oracle/run_oracle_local.py. The C++ node gets the same params
files as follower_node (LF_PARAMS, then every --params-file of the bench profile), use_sim_time and
the profile's '-p local_path_controller:<name>:=<value>' overrides (as a last temp params file). It starts only when
control_external is true as follower_node will see it (params files in order, then -p overrides).
"""
import atexit
import ctypes
import os
import signal
import subprocess
import tempfile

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


def controller_overrides(extra):
    """'-p local_path_controller:<name>:=<value>' of the profile as {name: bool | float | str}.
    Every local_path_controller parameter is a double or a bool, so numbers become floats."""
    out = {}
    for i, a in enumerate(extra[:-1]):
        if a in ('-p', '--param') and extra[i + 1].startswith('local_path_controller:'):
            name, value = extra[i + 1].split(':', 1)[1].split(':=', 1)
            if value.lower() in ('true', 'false'):
                out[name] = value.lower() == 'true'
            else:
                try:
                    out[name] = float(value)
                except ValueError:
                    out[name] = value
    return out


def write_overrides(overrides, directory=None):
    """Temp params file with the node-scoped section (a global -p loses to the node section of
    local_cpp.yaml, a later params file wins). Returns its path."""
    fd, path = tempfile.mkstemp(prefix='local_path_controller_', suffix='.yaml', dir=directory)
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump({'local_path_controller': {'ros__parameters': overrides}}, f, sort_keys=False)
    return path


def cpp_args(files, extra, overrides_file=None):
    """The C++ node gets the same params files, then the profile overrides file as the last one."""
    out = ['--ros-args']
    for path in files + ([overrides_file] if overrides_file else []):
        out += ['--params-file', path]
    return out + ['-p', 'use_sim_time:=true']


def executable():
    """The installed binary, started directly (`ros2 run` would leave an orphaned child on kill).
    LF_CPP_EXE overrides it (tests)."""
    if os.environ.get('LF_CPP_EXE'):
        return os.environ['LF_CPP_EXE']
    from ament_index_python.packages import get_package_prefix
    return os.path.join(get_package_prefix('line_follower_control'), 'lib', 'line_follower_control',
                        'local_path_controller')


def _die_with_parent():
    """Child side of fork: SIGTERM when the follower process dies, even without atexit."""
    ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)   # PR_SET_PDEATHSIG = 1


class CppController:
    """The C++ node process (proc None when control_external is off). stop() may be called twice.
    Same process group as the follower (bench's killpg reaches it)."""

    def __init__(self, extra, default_params):
        files = param_files(extra, default_params)
        self.proc = None
        self.overrides_file = None
        if control_external(files, extra):
            overrides = controller_overrides(extra)
            if overrides:
                self.overrides_file = write_overrides(overrides)
            self.proc = subprocess.Popen([executable(), *cpp_args(files, extra, self.overrides_file)],
                                         preexec_fn=_die_with_parent)
        atexit.register(self.stop)

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        if self.overrides_file is not None:
            try:
                os.unlink(self.overrides_file)
            except OSError:
                pass
            self.overrides_file = None
