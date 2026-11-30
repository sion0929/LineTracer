#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/lf-v8/install/setup.bash
unset FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
OUT=~/lf-v8/bench
for mode in split single; do
  setsid ros2 launch line_follower robot.launch.py mode:=$mode camera:=false base:=false start_delay:=0.0 params_file:=$OUT/params_v7.yaml > $OUT/launch_check_$mode.log 2>&1 &
  L=$!
  sleep 8
  FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_shm.xml ros2 bag play ~/line-follower-17cfc64/isaac-30hz-long --playback-duration 60 > /dev/null 2>&1
  sleep 3
  kill -INT -$L; sleep 4; kill -9 -$L 2>/dev/null; sleep 2
  echo "== $mode"; grep -E 'callback ms: image|settings' $OUT/launch_check_$mode.log | sed 's/.*image n=\([0-9]*\).*p95=\([0-9.]*\) |.*/\1 \2/' | cut -c1-120 | tr '\n' ' '; echo
done
