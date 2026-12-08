#!/bin/bash
# V20 (origin/main 19f6f7f) real-robot run, 1208 calibration, top speed 0.15 m/s. THE ROBOT MOVES after 20 s.
unset DISPLAY
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/lf_run_1205/v20/install/setup.bash
P=$(ros2 pkg prefix line_follower)/share/line_follower/config
exec ros2 launch line_follower robot.launch.py mode:=split camera_calib:=calib_real_1208.yaml x_near:=0.350 \
  extra_params:=$P/competition.yaml,$P/real_board_a.yaml,$HOME/lf_run_1205/tools/v20_speed_0p15.yaml "$@"
