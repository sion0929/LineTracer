#!/bin/bash
# 제어 파트 코너 overlay만 얹은 실차 주행 (2026-12-09, 총괄). 코드는 P6 설치본(~/lf_run_1205/p6) 그대로, 아무것도 합치지 않음.
# run_p6.sh와 같은 설정에서 마지막 overlay(p6 폴더의 overlay_corner_alat010.yaml)만 제어 사본의 파일로 바꾼다.
#   bash ~/lf_run_1205/tools/run_ctrl.sh [1|2|pivot]        (기본 1)
#     1     = overlay_corner_fast_1_alat010.yaml     a_lat 0.05 -> 0.10            (제어 README: 먼저 이것)
#     2     = overlay_corner_fast_2_alat012_seg.yaml a_lat 0.12 + speed_law seg    (1단계가 괜찮으면)
#     pivot = overlay_corner_pivot.yaml              날카로운 코너 제자리 선회 + a_lat 0.15
# 출발: run_p6.sh와 같다(wait_go). '준비완료 READY' 로그가 뜨면 다른 터미널에서 bash ~/lf_run_1205/tools/go.sh,
#       정지는 bash ~/lf_run_1205/tools/stop.sh, 끝낼 때는 이 터미널에서 Ctrl+C.
# 중단 기준(제어 README): 코너에서 선을 약 5 cm 넘게 벗어남, 제자리 헛돌기, 코너 놓침 -> 바로 stop.sh.
STAGE=${1:-1}
[ $# -gt 0 ] && shift
case "$STAGE" in
  1) OV=overlay_corner_fast_1_alat010.yaml ;;
  2) OV=overlay_corner_fast_2_alat012_seg.yaml ;;
  pivot) OV=overlay_corner_pivot.yaml ;;
  *) echo "사용법: run_ctrl.sh [1|2|pivot] [launch 인자...]"; exit 1 ;;
esac
C=/home/a/orca/workspaces/LineTracer/제어/src/line_follower/config
[ -f "$C/$OV" ] || { echo "제어 overlay가 없다: $C/$OV"; exit 1; }
unset DISPLAY
export LF_FAR_CONE=${LF_FAR_CONE-off}
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/lf_run_1205/p6/install/setup.bash
P=$(ros2 pkg prefix line_follower)/share/line_follower/config
EXTRA=$P/competition.yaml,$P/real_board_a.yaml,$P/speed_max_0p25.yaml,$P/overlay_4th.yaml,$P/overlay_blackhat_tuned.yaml,$P/overlay_shake_skip.yaml,$P/overlay_speed_0p26.yaml,$C/$OV
echo "[run_ctrl] 제어 단계 $STAGE: $C/$OV"
bash ~/lf_run_1205/tools/kill_orphans.sh                # 지난 주행의 고아 planning/control 정리
trap 'bash ~/lf_run_1205/tools/kill_orphans.sh' EXIT   # 끝날 때도 (go_gate draft가 못 끄는 것)
ros2 launch line_follower robot.launch.py mode:=split wait_go:=true camera_calib:=calib_real_1208.yaml x_near:=0.350 extra_params:=$EXTRA "$@"
