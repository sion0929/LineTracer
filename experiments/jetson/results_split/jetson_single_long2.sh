#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/lf-v8/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
B=~/line-follower-17cfc64; OUT=~/lf-v8/bench
python3 ~/lf-v6/bench_v6_replay.py node $OUT/single_long_v7.csv --backend rule --ros-args --params-file $OUT/params_v7.yaml -p use_sim_time:=false > $OUT/single_long_v7.log 2>&1 &
N=$!
sleep 8
ros2 bag play $B/isaac-30hz-long --playback-duration 150 > $OUT/play_single2.log 2>&1
sleep 3
kill -INT $N; sleep 4; kill -9 $N 2>/dev/null
python3 - <<'PY'
import csv
rows=list(csv.DictReader(open('/home/a/lf-v8/bench/single_long_v7.csv')))
cb=sorted(float(r['callback_ms']) for r in rows)
print('frames handled', len(rows), 'of ~4500; callback p50 %.1f p95 %.1f' % (cb[len(cb)//2], cb[int(.95*len(cb))]))
PY
