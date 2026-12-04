#!/usr/bin/env python3
"""Exercise robot.launch.py argument handling without ROS (KCR2 check).

Stubs the launch/ament imports, calls the real _nodes() with several argument combinations,
and checks the environment variables it would set.  Also checks that the simulation launches
never set LF_CAMERA_CALIB and that setup.py installs config/*.yaml.
"""
import importlib.util
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / 'src/line_follower'
LAUNCH = PKG / 'launch/robot.launch.py'
DEFAULTS = {}


class PackageNotFoundError(Exception):
    pass


def _pkg(name):
    if name == 'line_follower':
        return str(PKG)
    raise PackageNotFoundError(name)


class SetEnvironmentVariable:
    def __init__(self, name, value):
        self.name, self.value = name, value


class Node:
    def __init__(self, *a, **k):
        pass


class TimerAction:
    def __init__(self, *a, **k):
        pass


class LogInfo:
    def __init__(self, *a, **k):
        pass


class OpaqueFunction:
    def __init__(self, *a, **k):
        pass


class LaunchDescription:
    def __init__(self, actions):
        self.actions = actions


class DeclareLaunchArgument:
    def __init__(self, name, default_value='', description=''):
        DEFAULTS[name] = default_value


class LaunchConfiguration:
    def __init__(self, name):
        self.name = name

    def perform(self, context):
        return context.get(self.name, DEFAULTS.get(self.name, ''))


def stub_modules():
    mods = {}

    def mod(name, **attrs):
        m = types.ModuleType(name)
        for k, val in attrs.items():
            setattr(m, k, val)
        sys.modules[name] = m
        mods[name] = m
        return m

    pkg = mod('ament_index_python.packages', get_package_share_directory=_pkg,
             PackageNotFoundError=PackageNotFoundError)
    mod('ament_index_python', packages=pkg)
    launch = mod('launch', LaunchDescription=LaunchDescription)
    mod('launch.actions', DeclareLaunchArgument=DeclareLaunchArgument, LogInfo=LogInfo,
        OpaqueFunction=OpaqueFunction, SetEnvironmentVariable=SetEnvironmentVariable,
        TimerAction=TimerAction)
    mod('launch.substitutions', LaunchConfiguration=LaunchConfiguration)
    lr = mod('launch_ros')
    mod('launch_ros.actions', Node=Node)
    launch.actions = sys.modules['launch.actions']
    launch.substitutions = sys.modules['launch.substitutions']
    lr.actions = sys.modules['launch_ros.actions']


def env_of(actions):
    return {a.name: a.value for a in actions if isinstance(a, SetEnvironmentVariable)}


def main():
    stub_modules()
    spec = importlib.util.spec_from_file_location('robot_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.generate_launch_description()

    ok = True

    def check(name, cond, detail=''):
        nonlocal ok
        ok &= cond
        print(f'{name}: {"OK" if cond else "FAIL"} {detail}')

    base = dict(DEFAULTS)
    e = env_of(mod._nodes(base))
    check('default calib', e.get('LF_CAMERA_CALIB', '').endswith('config/calib_real_1205.yaml'),
          e.get('LF_CAMERA_CALIB'))
    check('default x_near', e.get('LF_X_NEAR') == '0.350', e.get('LF_X_NEAR'))

    e = env_of(mod._nodes(dict(base, camera_calib='calib_real_1204.yaml')))
    check('1204 switch', e.get('LF_CAMERA_CALIB', '').endswith('config/calib_real_1204.yaml'),
          e.get('LF_CAMERA_CALIB'))

    e = env_of(mod._nodes(dict(base, camera_calib='')))
    check("camera_calib='' leaves env", 'LF_CAMERA_CALIB' not in e)

    e = env_of(mod._nodes(dict(base, x_near='')))
    check("x_near='' leaves env", 'LF_X_NEAR' not in e)

    failed = False
    try:
        mod._nodes(dict(base, camera_calib='no_such_file.yaml'))
    except FileNotFoundError:
        failed = True
    check('missing calib raises', failed)

    for name in ('line_follower.launch.py', 'split.launch.py'):
        text = (PKG / 'launch' / name).read_text(encoding='utf-8')
        check(f'{name} no camera_calib', 'camera_calib' not in text)
    setup = (PKG / 'setup.py').read_text(encoding='utf-8')
    check('setup.py installs config/*.yaml', "glob('config/*.yaml')" in setup)

    print('RESULT:', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
