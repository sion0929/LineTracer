#!/bin/bash
# P6 = p5_pp7 (PR #26) + 1208 calibration (PR #28) + black-hat tuned (PR #27) + shake map skip.
# Same overlays as the 12-06 p5_pp7 runs (top speed 0.26). The robot moves only after go: bash ~/lf_run_1205/tools/go.sh (stop: stop.sh).
unset DISPLAY
export LF_FAR_CONE=${LF_FAR_CONE-off}
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/lf_run_1205/p6/install/setup.bash
P=$(ros2 pkg prefix line_follower)/share/line_follower/config
EXTRA=$P/competition.yaml,$P/real_board_a.yaml,$P/speed_max_0p25.yaml,$P/overlay_4th.yaml,$P/overlay_blackhat_tuned.yaml,$P/overlay_shake_skip.yaml,$P/overlay_speed_0p26.yaml,$P/overlay_corner_alat010.yaml
exec ros2 launch line_follower robot.launch.py mode:=split wait_go:=true camera_calib:=calib_real_1208.yaml x_near:=0.350 extra_params:=$EXTRA "$@"
