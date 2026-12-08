"""Real robot, one line (rule R3): camera + base + line follower; the robot moves 20 s after launch.

    ros2 launch line_follower robot.launch.py [mode:=single|split] [control:=python|cpp] [camera:=true] [base:=true]
                                              [start_after:=20.0] [start_delay:=2.0] [params_file:=<robot.yaml>]
                                              [extra_params:=<a.yaml>,<b.yaml>]
                                              [camera_calib:=calib_real_1205.yaml] [x_near:=0.350]

- camera_calib / x_near default to the real-robot model measured on 2026-12-05
                (calib_real_1205.yaml, x_near 0.350); camera_calib:=calib_real_1204.yaml
                switches back to the 12-04 estimate, and '' leaves the environment as it is.

- extra_params  overlays on top of robot.yaml (later wins): give only the keys that change.
                params_file REPLACES robot.yaml - a partial file there silently falls back to the
                node defaults (threshold line test, v_max 0.25).

- control:=cpp  runs the C++ local_path_controller with config/local_cpp.yaml overlaid (instead of Python control).
- camera:=true  starts our CSI camera node (line_follower csi_camera: IMX219 1640x1232@30 -> 640x480),
                exposure fixed at exposure_ns (8.33 ms, 0 = auto).
- base:=true    starts the TurtleBot3 base driver without the LiDAR (turtlebot3_node turtlebot3_ros:
                /odom, /imu, /cmd_vel over the OpenCR) when the package is installed; otherwise a
                warning and the base must be started by hand.
- wait_go:=true (split, field runs; NOT rule R3) the robot drives when you press Enter in this
                terminal after the green '준비 완료 READY' banner, instead of start_after. Every node
                starts at start_delay; control_node holds /cmd_vel at zero until the go gate
                (split/go_gate.py) says GO. 's' Enter = stop, 'f' Enter = force GO before READY.
                Without a terminal: ros2 service call /lf/go (or /lf/stop) std_srvs/srv/Trigger.
- mode:=split   runs the split nodes (4 nodes, or 5 with use_path_map_node true; docs/NODE_DEV_GUIDE.md)
                instead of follower_node.
- camera_respawn  restarts the camera node if its process ever exits (respawn_delay 2 s; system
                part 2026-12-06). The node itself retries a failing capture, this only covers a
                crash. camera_respawn:=false = the old behaviour. camera_respawn_max (10) caps the
                restarts, so a camera that dies at every start does not loop forever.
                Any exit counts, rc 0 included: 'kill <pid>' brings it back after 2 s, so stop the
                whole launch to stop the camera. The budget is per launch and never refills; each
                exit and the last one ('respawn budget used up: NO CAMERA') are logged.
- camera_acquire_wait_ns  nvarguscamerasrc acquire-wait [ns]; 0 (default) keeps the element's 5 s.
- cv_threads    sets LF_CV_THREADS for the split nodes (cv2.setNumThreads; '' = OpenCV default, all
                cores). 3 gave the same perception time with 12 % less CPU on the Jetson (system bench).
- heavy_nice    runs perception/map/planning under 'nice -n N' so the camera, base and recorder win
                CPU contention; 0 (default) = off.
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


def _camera_exit_log(max_retries):
    """on_exit for the camera Node: one line per exit, and a loud one once respawn has given up.

    launch respawns on any exit (rc 0 too) and logs nothing when respawn_max_retries is used up,
    so after that there would be no camera and no log line. Exits during launch shutdown are not
    counted (launch does not respawn then either).
    """
    exits = [0]

    def on_exit(event, context):
        if context.is_shutdown:
            return None
        exits[0] += 1
        n, rc = exits[0], event.returncode
        if 0 <= max_retries < n:
            return [LogInfo(msg=f'[robot.launch] csi_camera exited (rc {rc}), exit {n}: respawn budget '
                                f'{max_retries} used up, NO CAMERA until this launch is restarted')]
        cap = 'no limit' if max_retries < 0 else f'{n}/{max_retries}'
        return [LogInfo(msg=f'[robot.launch] csi_camera exited (rc {rc}): respawn {cap} in 2 s unless '
                            'launch is shutting down (stop the launch, not the camera, to turn it off)')]
    return on_exit


def _nodes(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    params = lc('params_file')
    # extra_params: overlays applied AFTER params_file (later files win), e.g. the day-1 comparisons
    extras = [f.strip() for f in lc('extra_params').split(',') if f.strip()]
    for f in extras:
        if not os.path.isfile(f):
            raise FileNotFoundError(f'extra_params: {f} not found')
    cpp = lc('control') == 'cpp'
    if cpp:   # C++ local_path_controller drives (config/local_cpp.yaml overlay, after the others)
        extras.append(os.path.join(get_package_share_directory('line_follower'), 'config', 'local_cpp.yaml'))
    common = {'use_sim_time': False}
    out = []
    profile = lc('dds_profile')
    if profile and not os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        out.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', profile))
    # camera_calib / x_near: real-camera model for vision.py (read at import, so set before the
    # nodes start). Defaults are the real-robot model measured on 2026-12-05; '' leaves the
    # environment as it is.
    calib = lc('camera_calib')
    if calib:
        if os.sep not in calib:   # a bare name: a file in the package config folder
            calib = os.path.join(get_package_share_directory('line_follower'), 'config', calib)
        if not os.path.isfile(calib):
            raise FileNotFoundError(f'camera_calib: {calib} not found')
        out.append(SetEnvironmentVariable('LF_CAMERA_CALIB', calib))
    if lc('x_near'):
        out.append(SetEnvironmentVariable('LF_X_NEAR', lc('x_near')))
    if lc('cv_threads'):
        out.append(SetEnvironmentVariable('LF_CV_THREADS', lc('cv_threads')))
    if lc('camera') == 'true':
        respawn = lc('camera_respawn') == 'true'
        max_retries = int(lc('camera_respawn_max') or -1)
        out.append(Node(package='line_follower', executable='csi_camera', name='csi_camera',
                        output='screen', respawn=respawn, respawn_delay=2.0 if respawn else None,
                        respawn_max_retries=max_retries,
                        **({'on_exit': _camera_exit_log(max_retries)} if respawn else {}),
                        parameters=[{'sensor_id': int(lc('sensor_id')),
                                     'exposure_ns': int(lc('exposure_ns')),
                                     'flip_method': int(lc('flip_method')),
                                     'acquire_wait_ns': int(lc('camera_acquire_wait_ns'))}]))
    if lc('base') == 'true':
        try:
            share = get_package_share_directory('turtlebot3_bringup')
            get_package_share_directory('turtlebot3_node')
            model = lc('tb3_model')
            out.append(Node(package='turtlebot3_node', executable='turtlebot3_ros', output='screen',
                            # Jazzy turtlebot3_node: 'namespace' must be set or it aborts, and the
                            # stock yaml subscribes TwistStamped while our nodes publish Twist.
                            parameters=[os.path.join(share, 'param', f'{model}.yaml'),
                                        {'namespace': '', 'enable_stamped_cmd_vel': False}],
                            arguments=['-i', lc('usb_port')]))
        except PackageNotFoundError:
            out.append(LogInfo(msg='[robot.launch] turtlebot3_node is not installed: start the base '
                                   '(OpenCR: /odom, /imu, /cmd_vel) separately'))
    # rule R3 is kept here, whatever the yaml files say: nothing that can publish /cmd_vel moves
    # before start_after seconds. The sensing nodes start earlier (start_delay) so the pose
    # estimator measures the IMU rest pitch while the robot stands still.
    delay, after = float(lc('start_delay')), float(lc('start_after'))
    nice = int(lc('heavy_nice') or 0)
    heavy_prefix = {'prefix': f'nice -n {nice}'} if nice > 0 else {}
    wait_go = lc('wait_go') == 'true'
    if lc('mode') == 'split':
        from line_follower.split.params import split_nodes, write_all_nodes
        split_params = [write_all_nodes(params)] + [write_all_nodes(f) for f in extras]
        if wait_go and cpp:
            raise RuntimeError('wait_go:=true supports control:=python only')
        for n in split_nodes(paths=[params, *extras]):
            if cpp and n == 'control_node':
                continue
            moves = n in ('planning_node', 'control_node')          # control publishes /cmd_vel
            heavy = heavy_prefix if n in ('perception_node', 'map_node', 'planning_node') else {}
            own = [{'start_hold_s': 0.0}] if moves else []
            if wait_go and n == 'control_node':
                own.append({'start_signal': True})                   # zero /cmd_vel until the gate says GO
            node = Node(package='line_follower', executable=n, name=n, output='screen', **heavy,
                        parameters=[*split_params, *own, common])
            # wait_go: everything is up early (GO only flips /lf/drive); else rule R3 timing
            out.append(TimerAction(period=max(after, delay) if moves and not wait_go else delay, actions=[node]))
        if cpp:
            out.append(TimerAction(period=max(after, delay), actions=[
                Node(package='line_follower_control', executable='local_path_controller',
                     name='local_path_controller', output='screen', parameters=[*split_params, common])]))
        if wait_go:
            # field runs: the go gate reads Enter from this terminal and flips /lf/drive (the params
            # files give it rest_pitch_auto); start_after is not used then
            out.append(TimerAction(period=delay, actions=[
                Node(package='line_follower', executable='go_gate', name='go_gate', output='screen',
                     parameters=[*split_params, {'min_ready': float(lc('go_min_ready'))}, common])]))
    else:
        if wait_go:
            raise RuntimeError('wait_go:=true needs mode:=split (single mode keeps rule R3, start_after)')
        # one node senses and drives: it starts at start_delay and holds /cmd_vel at zero for the rest
        hold = {'start_hold_s': max(0.0, after - delay)}
        out.append(TimerAction(period=delay, actions=[
            Node(package='line_follower', executable='follower_node', name='follower_node',
                 output='screen', parameters=[params, *extras, hold, common])]))
        if cpp:
            out.append(TimerAction(period=after, actions=[
                Node(package='line_follower_control', executable='local_path_controller',
                     name='local_path_controller', output='screen', parameters=[params, *extras, common])]))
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
        DeclareLaunchArgument('control', default_value='python',
                              description='python | cpp (C++ local_path_controller, config/local_cpp.yaml)'),
        DeclareLaunchArgument('camera_calib', default_value='calib_real_1205.yaml',
                              description="camera model yaml (sets LF_CAMERA_CALIB); a bare name is looked up "
                                          "in the package config folder, e.g. calib_real_1204.yaml. '' = unchanged"),
        DeclareLaunchArgument('x_near', default_value='0.350',
                              description="nearest ground written [m] (sets LF_X_NEAR), e.g. 0.350. '' = unchanged"),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('camera_respawn', default_value='true',
                              description='restart the camera node if its process exits (respawn_delay 2 s)'),
        DeclareLaunchArgument('camera_respawn_max', default_value='10',
                              description='at most this many camera restarts per launch (-1 = no limit)'),
        DeclareLaunchArgument('camera_acquire_wait_ns', default_value='0',
                              description='nvarguscamerasrc acquire-wait [ns]; 0 = element default (5 s). '
                                          'Not tried on the camera yet'),
        DeclareLaunchArgument('cv_threads', default_value='',
                              description="LF_CV_THREADS for the split nodes (cv2.setNumThreads); '' = OpenCV default"),
        DeclareLaunchArgument('heavy_nice', default_value='0',
                              description='nice level for perception/map/planning (0 = off)'),
        DeclareLaunchArgument('sensor_id', default_value='0', description='CSI slot (IMX219-A = 0)'),
        DeclareLaunchArgument('flip_method', default_value='2',
                              description='nvvidconv flip-method: 0 = none, 2 = rotate 180 deg '
                                          '(camera mounted upside down on our robot, 2026-12-04)'),
        DeclareLaunchArgument('exposure_ns', default_value='8333333',
                              description='fixed exposure [ns]: 8.33 ms = one 120 Hz lamp-flicker period (no '
                                          'rolling-shutter bands; blur is harmless, docs/VERSIONS.md), 0 = auto; gain stays auto'),
        DeclareLaunchArgument('base', default_value='true'),
        DeclareLaunchArgument('tb3_model', default_value='waffle_pi'),
        DeclareLaunchArgument('usb_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('start_after', default_value='20.0',
                              description='rule R3: the robot moves this long after launch. Single node: '
                                          'start_hold_s = start_after - start_delay is forced here (overrides '
                                          'any yaml). Split: planning and control nodes start at start_after'),
        DeclareLaunchArgument('wait_go', default_value='false',
                              description="split only, field runs: the robot drives when Enter is pressed "
                                          "in this terminal after the '준비 완료 READY' banner (go gate), not at "
                                          "start_after. false = rule R3"),
        DeclareLaunchArgument('go_min_ready', default_value='2.0',
                              description='wait_go: READY not before this many seconds after the gate starts'),
        DeclareLaunchArgument('start_delay', default_value='2.0',
                              description='the sensing nodes (single follower, split perception/map) start this '
                                          'long after launch and measure the IMU rest pitch while standing still'),
        OpaqueFunction(function=_nodes),
    ])
