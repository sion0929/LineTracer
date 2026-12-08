import os
from glob import glob
from setuptools import find_packages, setup

pkg = 'line_follower'


def tree(src, dst):
    out = []
    for root, _, files in os.walk(src):
        if files:
            rel = os.path.relpath(root, src)
            d = os.path.join('share', pkg, dst, rel) if rel != '.' else os.path.join('share', pkg, dst)
            out.append((d, [os.path.join(root, f) for f in files]))
    return out


setup(
    name=pkg,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        ('share/' + pkg + '/launch', glob('launch/*.py')),
        ('share/' + pkg + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + pkg + '/worlds', glob('worlds/*.sdf')),
    ] + tree('models', 'models'),
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'follower_node = line_follower.follower_node:main',
        # split mode (docs/architecture/NODE_SPLIT.md, launch/split.launch.py)
        'perception_node = line_follower.split.perception_node:main',
        'map_node = line_follower.split.map_node:main',
        'path_map_node = line_follower.split.path_map_node:main',
        'planning_node = line_follower.split.planning_node:main',
        'control_node = line_follower.split.control_node:main',
        'go_gate = line_follower.split.go_gate:main',
        # real robot (experiments/jetson/robot.launch.py, docs/REAL_ROBOT_SETUP.md)
        'csi_camera = line_follower.csi_camera:main',
    ]},
)
