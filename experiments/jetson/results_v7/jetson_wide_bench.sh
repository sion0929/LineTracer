#!/bin/bash
# V6 single-node replay timing on the Jetson: isaac-30hz bag (camera + odom, 360 frames, 12 s), 3 passes
source /opt/ros/jazzy/setup.bash
source ~/lf-v6/install/setup.bash
export ROS_DOMAIN_ID=77
B=~/line-follower-17cfc64
OUT=~/lf-v6/bench; mkdir -p $OUT
for pass in 1 2 3; do
  python3 ~/lf-v6/bench_v6_replay.py node $OUT/wide_pass$pass.csv --backend rule --ros-args --params-file ~/lf-v6/install/line_follower/share/line_follower/config/robot.yaml --params-file ~/lf-v6/bh.yaml -p use_sim_time:=false > $OUT/wide_pass$pass.log 2>&1 &
  NODE=$!
  sleep 6
  ros2 bag play $B/isaac-30hz > $OUT/play$pass.log 2>&1
  sleep 2
  kill -INT $NODE; wait $NODE 2>/dev/null
done
python3 - <<'PY'
import csv, glob, statistics as st
for f in sorted(glob.glob('/home/a/lf-v6/bench/wide_pass*.csv')):
    rows=list(csv.DictReader(open(f)))
    cb=sorted(float(r['callback_ms']) for r in rows); g=sorted(float(r['grid_ms']) for r in rows if r['grid_ms'] not in ('','None'))
    p=lambda a,q: a[min(len(a)-1,int(q*len(a)))] if a else float('nan')
    print(f.split('/')[-1], 'frames handled', len(rows), 'of 360', f'drop {100*(1-len(rows)/360):.1f}%', f'callback p50 {p(cb,.5):.1f} p95 {p(cb,.95):.1f} max {cb[-1]:.1f} ms', f'grid p95 {p(g,.95):.1f} ms')
PY
grep -h "settings:" $OUT/wide_pass1.log | cut -c1-260
