#!/bin/bash
# 정·역주행 공용 3거리 자동판단 실행 스크립트 (P6 + overlay_auto3.yaml -> planner: judge:auto3,freeze).
# 이 스크립트가 있는 리포 루트의 install/setup.bash를 우선 source한다.
#   bash run_auto3.sh [base|1|2|pivot] [launch 인자...]   (기본: base = overlay_corner_alat010)
set -e
STAGE=${1:-base}
[ $# -gt 0 ] && shift
case "$STAGE" in
  base)  OV_CTRL=overlay_corner_alat010.yaml ;;
  1)     OV_CTRL=overlay_corner_fast_1_alat010.yaml ;;
  2)     OV_CTRL=overlay_corner_fast_2_alat012_seg.yaml ;;
  pivot) OV_CTRL=overlay_corner_pivot.yaml ;;
  *) echo "사용법: run_auto3.sh [base|1|2|pivot] [launch 인자...]"; exit 1 ;;
esac
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
unset DISPLAY
export LF_FAR_CONE=${LF_FAR_CONE-off}
source /opt/ros/jazzy/setup.bash
[ -f ~/turtlebot3_ws/install/setup.bash ] && source ~/turtlebot3_ws/install/setup.bash
if [ -f "$REPO_ROOT/install/setup.bash" ]; then
  source "$REPO_ROOT/install/setup.bash"
else
  echo "[run_auto3] 먼저 빌드하세요: cd $REPO_ROOT && colcon build --packages-select line_follower_interfaces line_follower"
  exit 1
fi
P=$(ros2 pkg prefix line_follower)/share/line_follower/config
EXTRA=$P/competition.yaml,$P/real_board_a.yaml,$P/speed_max_0p25.yaml,$P/overlay_4th.yaml,$P/overlay_blackhat_tuned.yaml,$P/overlay_shake_skip.yaml,$P/overlay_speed_0p26.yaml,$P/$OV_CTRL,$P/overlay_auto3.yaml
echo "[run_auto3] 정·역주행 공용 3거리 자동판단 (judge:auto3,freeze), 제어=$OV_CTRL"
[ -x "$SCRIPT_DIR/kill_orphans.sh" ] && bash "$SCRIPT_DIR/kill_orphans.sh"
trap '[ -x "$SCRIPT_DIR/kill_orphans.sh" ] && bash "$SCRIPT_DIR/kill_orphans.sh"' EXIT
ros2 launch line_follower robot.launch.py mode:=split wait_go:=true camera_calib:=calib_real_1208.yaml x_near:=0.350 extra_params:=$EXTRA "$@"
