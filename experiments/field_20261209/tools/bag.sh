#!/bin/bash
# Record a run (camera video + all run topics) as a ROS bag on the external drive, auto-numbered.
#   ~/bag.sh           -> <drive>/bag/<LF_VERSION>_01, _02 ...   (version label of the code copy below)
#   ~/bag.sh <name>    -> <drive>/bag/<name>
# Order: start the launch first, then this. Stop this with ONE Ctrl+C BEFORE stopping the launch.
# Same topics and storage settings as ~/lf_run_1205/tools/rec.sh; only the drive path and code copy differ.
set -u
CODE=${LF_CODE:-$HOME/lf_run_1205/p5_pp7}          # code copy the launch runs from
TOPICS="/camera/image_raw /imu /odom /cmd_vel /lf/pose /lf/perception/frame /lf/map /lf/path"

BASE=""
for m in /mnt/ext2 "/media/a/외장"; do mountpoint -q "$m" && { BASE="$m/bag"; break; }; done
[ -n "$BASE" ] || { echo "외장하드가 마운트되어 있지 않다 (/mnt/ext2 또는 /media/a/외장)"; exit 1; }
mkdir -p "$BASE" || exit 1

if [ -z "${1:-}" ]; then
  PFX=$(cat "$CODE/LF_VERSION" 2>/dev/null || echo run)
  n=1; while [ -e "$BASE/${PFX}_$(printf %02d $n)" ]; do n=$((n+1)); done
  NAME="${PFX}_$(printf %02d $n)"
else
  NAME=$1
fi
OUT="$BASE/$NAME"
[ -e "$OUT" ] && { echo "이미 있다: $OUT (다른 이름을 쓴다)"; exit 1; }

FREE=$(df -P -BG "$BASE" | awk 'NR==2{print $4+0}')
[ "$FREE" -ge 10 ] || { echo "외장하드 여유 ${FREE} GB: 10 GB 미만이라 녹화하지 않는다"; exit 1; }

set +u
source /opt/ros/jazzy/setup.bash
source "$CODE/install/setup.bash"
set -u
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix line_follower)/share/line_follower/config/fastdds_shm.xml

if [ -z "${BAG_DRY:-}" ]; then
  LIVE=$(timeout 8 ros2 topic list 2>/dev/null)
  for t in $TOPICS; do echo "$LIVE" | grep -q -x "$t" || echo "  경고: $t 토픽이 아직 안 보인다 (launch가 떠 있는지 확인)"; done
fi
echo "=================================================="
echo "  녹화 -> $OUT"
echo "  여유 ${FREE} GB (raw 영상 약 1.5 GB/분 -> 약 $((FREE*10/15))분)"
echo "  끝낼 때: Ctrl+C 한 번 (launch보다 먼저)"
echo "=================================================="
CMD=(ros2 bag record --output "$OUT" --storage mcap --storage-preset-profile zstd_fast --topics $TOPICS)
[ -n "${BAG_DRY:-}" ] && { echo "DRY: ${CMD[*]}"; exit 0; }
exec "${CMD[@]}"
