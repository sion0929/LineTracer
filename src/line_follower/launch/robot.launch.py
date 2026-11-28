"""Real robot, one line (rule R3): camera + base + line follower, the follower starts after 20 s.

    ros2 launch line_follower robot.launch.py [mode:=single|split] [camera:=true] [base:=true]
                                              [start_delay:=20.0] [params_file:=<robot.yaml>]
                                              [extra_params:=<a.yaml>,<b.yaml>]

- extra_params  overlays on top of robot.yaml (later wins): give only the keys that change.
                params_file REPLACES robot.yaml - a partial file there silently falls back to the
                node defaults (threshold line test, v_max 0.25).

- camera:=true  starts our CSI camera node (line_follower csi_camera: IMX219 1640x1232@30 -> 640x480).
- base:=true    starts the TurtleBot3 base driver without the LiDAR (turtlebot3_node turtlebot3_ros:
                /odom, /imu, /cmd_vel over the OpenCR) when the package is installed; otherwise a
                warning and the base must be started by hand.
- mode:=split   runs the four split nodes (docs/NODE_DEV_GUIDE.md) instead of follower_node.
- dds_profile: a Fast DDS profile with a 16 MB shared-memory segment (config/fastdds_shm.xml) is set
                for every node unless FASTRTPS_DEFAULT_PROFILES_FILE is already set; '' turns it off.
                Without it the four-node mode lost a third of the camera frames on the Jetson.
The start log of the follower prints the perception settings and the code version.
Installed into the line_follower share by experiments/jetson/Dockerfile.jazzy-l4t.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    params = lc('params_file')
    # extra_params: overlays applied AFTER params_file (later files win), e.g. the day-1 comparisons
    extras = [f.strip() for f in lc('extra_params').split(',') if f.strip()]
    for f in extras:
        if not os.path.isfile(f):
            raise FileNotFoundError(f'extra_params: {f} not found')
    common = {'use_sim_time': False}
    out = []
    profile = lc('dds_profile')
    if profile and not os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        out.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', profile))
    if lc('camera') == 'true':
        out.append(Node(package='line_follower', executable='csi_camera', name='csi_camera',
                        output='screen', parameters=[{'sensor_id': int(lc('sensor_id'))}]))
    if lc('base') == 'true':
        try:
            share = get_package_share_directory('turtlebot3_bringup')
            get_package_share_directory('turtlebot3_node')
            model = lc('tb3_model')
            out.append(Node(package='turtlebot3_node', executable='turtlebot3_ros', output='screen',
                            parameters=[os.path.join(share, 'param', f'{model}.yaml')],
                            arguments=['-i', lc('usb_port')]))
        except PackageNotFoundError:
            out.append(LogInfo(msg='[robot.launch] turtlebot3_node is not installed: start the base '
                                   '(OpenCR: /odom, /imu, /cmd_vel) separately'))
    if lc('mode') == 'split':
        from line_follower.split.params import SPLIT_NODES, write_all_nodes
        split_params = [write_all_nodes(params)] + [write_all_nodes(f) for f in extras]
        follower = [Node(package='line_follower', executable=n, name=n, output='screen',
                         parameters=[*split_params, common]) for n in SPLIT_NODES]
    else:
        follower = [Node(package='line_follower', executable='follower_node', name='follower_node',
                         output='screen', parameters=[params, *extras, common])]
    out.append(TimerAction(period=float(lc('start_delay')), actions=follower))
    return out


def generate_launch_description():
    params_file = os.path.join(get_package_share_directory('line_follower'), 'config', 'robot.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params_file),
        DeclareLaunchArgument('extra_params', default_value='',
                              description='comma-separated overlay yaml files applied after params_file'),
        DeclareLaunchArgument('dds_profile', default_value=os.path.join(
            get_package_share_directory('line_follower'), 'config', 'fastdds_shm.xml')),
        DeclareLaunchArgument('mode', default_value='single', description='single | split'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('sensor_id', default_value='0', description='CSI slot (IMX219-A = 0)'),
        DeclareLaunchArgument('base', default_value='true'),
        DeclareLaunchArgument('tb3_model', default_value='waffle_pi'),
        DeclareLaunchArgument('usb_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('start_delay', default_value='2.0',
                              description='the follower process starts this long after launch; it then stands '
                                          'still start_hold_s (robot.yaml 18 s) measuring the IMU rest pitch '
                                          'before moving: 20 s in all (rule R3)'),
        OpaqueFunction(function=_nodes),
    ])
