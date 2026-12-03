import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from line_follower.split.params import fast_world_sdf


def gz_actions(context):
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gui = LaunchConfiguration('gui').perform(context)
    world = fast_world_sdf(LaunchConfiguration('world').perform(context),
                           LaunchConfiguration('rtf').perform(context))
    gz_args = '-r -v 2 ' + ('' if gui == 'true' else '-s --headless-rendering ') + world
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    pkg = get_package_share_directory('line_follower')

    delay = LaunchConfiguration('start_delay')
    params = LaunchConfiguration('params')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('start_delay', default_value='20.0'),
        DeclareLaunchArgument('rtf', default_value='1.0',
                              description='Gazebo real-time factor: 1.0 = real time, '
                                          '4.0 = 4x, 0 = uncapped max speed'),
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'line_track.sdf')),
        # mode:=rule (default) or mode:=dl picks config/<mode>.yaml; params:=<file> overrides it
        DeclareLaunchArgument('mode', default_value='rule'),
        DeclareLaunchArgument('params', default_value=PythonExpression(
            ["'", os.path.join(pkg, 'config'), "/' + '", LaunchConfiguration('mode'), "' + '.yaml'"])),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models')),
        OpaqueFunction(function=gz_actions),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}],
             output='screen'),
        TimerAction(period=delay, actions=[
            Node(package='line_follower', executable='follower_node', name='follower_node',
                 parameters=[params, {'use_sim_time': True}], output='screen')]),
    ])
