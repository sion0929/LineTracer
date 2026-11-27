#!/bin/bash
# four-node V7 timing, default DDS vs FastDDS with a 16 MB shared-memory segment (images are 921 KB)
source /opt/ros/jazzy/setup.bash
source ~/lf-v8/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
OUT=~/lf-v8/bench
for mode in default shm; do
  if [ $mode = shm ]; then export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_shm.xml; else unset FASTRTPS_DEFAULT_PROFILES_FILE; fi
  setsid ros2 launch line_follower robot.launch.py mode:=split camera:=false base:=false start_delay:=0.0 params_file:=$OUT/params_v7.yaml > $OUT/split_dds_$mode.log 2>&1 &
  L=$!
  sleep 8
  ros2 bag play ~/line-follower-17cfc64/isaac-30hz-long --playback-duration 90 > /dev/null 2>&1
  sleep 3
  kill -INT -$L; sleep 4; kill -9 -$L 2>/dev/null; sleep 2
  echo "== $mode"; grep 'perception_node.*callback ms: image' $OUT/split_dds_$mode.log | sed 's/.*image n=\([0-9]*\).*p95=\([0-9.]*\) |.*/\1 \2/' | tr '\n' ' '; echo
  grep 'map_node.*callback ms: frame' $OUT/split_dds_$mode.log | sed 's/.*frame n=\([0-9]*\).*/\1/' | tr '\n' ' '; echo
done
