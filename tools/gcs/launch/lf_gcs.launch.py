"""Development GCS for main's line_follower runtime (view and recording only).

Run next to the runtime, in a second terminal of the same container / ROS domain:

    ros2 launch line_follower line_follower.launch.py             # or control:=cpp, planner options
    ros2 launch line_follower_gcs lf_gcs.launch.py                # window + adapter + recorder

Arguments: use_sim_time (default true), camera:=raw|debug (/camera/image_raw or
/line_follower/debug, which needs follower_node's debug_image parameter), record_on_start
(default false; the bag starts once the adapter has a run id, i.e. at the first /cmd_vel move),
ui (default true; false = no window, the bridge and recorder still run).
The adapter turns /lf/* and /cmd_vel into /mission/gcs_snapshot and /mission/state. Nothing
here publishes /cmd_vel; the mission start/kill buttons are disabled, the bag buttons work.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('line_follower_gcs')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    camera_topic = PythonExpression(
        ["'/line_follower/debug' if '", LaunchConfiguration('camera'), "' == 'debug' else '/camera/image_raw'"])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('camera', default_value='raw'),
        DeclareLaunchArgument('record_on_start', default_value='false'),
        DeclareLaunchArgument('ui', default_value='true'),
        Node(package='line_follower_gcs', executable='lf_gcs_adapter', name='lf_gcs_adapter',
             parameters=[sim_time], output='screen'),
        Node(package='line_follower_gcs', executable='gcs_bridge', name='gcs_bridge',
             parameters=[sim_time, {'camera_topic': camera_topic}], output='screen'),
        Node(package='line_follower_gcs', executable='gcs_command', name='gcs_command',
             parameters=[sim_time], output='screen'),
        Node(package='line_follower_gcs', executable='gcs_recorder', name='gcs_recorder',
             parameters=[sim_time, {'topics_file': share + '/config/lf_record_topics.json',
                                    'record_on_start': PythonExpression(
                                        ["'", LaunchConfiguration('record_on_start'), "'.lower() == 'true'"])}],
             output='screen'),
        Node(package='line_follower_gcs', executable='gcs_mission_manager', name='gcs_mission_manager',
             parameters=[sim_time, {'mission_commands': False}], output='screen',
             condition=IfCondition(LaunchConfiguration('ui'))),
    ])
