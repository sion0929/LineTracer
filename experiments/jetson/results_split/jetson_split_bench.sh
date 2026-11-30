#!/bin/bash
# V7/V8 four-node timing on the Jetson: robot.launch mode:=split (the real-robot path, camera and base off), isaac-30hz-long bag 150 s
source /opt/ros/jazzy/setup.bash
source ~/lf-v8/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
OUT=~/lf-v8/bench; mkdir -p $OUT
for cfg in v7 v8; do
  P=$OUT/params_$cfg.yaml
  python3 - "$P" "$cfg" <<'PY'
import sys, yaml
src = '/home/a/lf-v8/install/line_follower/share/line_follower/config/robot.yaml'
d = yaml.safe_load(open(src))
key = next(iter(d))
p = d[key]['ros__parameters']
if sys.argv[2] == 'v8':
    p.update(map_near_priority=True, map_near_margin=0, map_far_confirm=3)
else:
    p.update(map_near_priority=False, map_far_confirm=0)
p['use_sim_time'] = False
yaml.safe_dump(d, open(sys.argv[1], 'w'))
PY
  ros2 launch line_follower robot.launch.py mode:=split camera:=false base:=false start_delay:=0.0 params_file:=$P > $OUT/split_$cfg.log 2>&1 &
  L=$!
  sleep 8
  ros2 bag play ~/line-follower-17cfc64/isaac-30hz-long --playback-duration 150 > $OUT/play_$cfg.log 2>&1
  sleep 3
  kill -INT $L; wait $L 2>/dev/null
  echo "== $cfg"; grep -E "callback ms|settings" $OUT/split_$cfg.log | cut -c1-260
done
