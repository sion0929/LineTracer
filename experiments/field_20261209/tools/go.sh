#!/bin/bash
# GO for run_p6.sh (wait_go): calls the go_gate service /lf/go.
source /opt/ros/jazzy/setup.bash; source ~/lf_run_1205/p6/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix line_follower)/share/line_follower/config/fastdds_shm.xml
exec ros2 service call /lf/go std_srvs/srv/Trigger
