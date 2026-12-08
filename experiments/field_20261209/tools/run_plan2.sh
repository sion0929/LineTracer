#!/bin/bash
# 판단 2단계 실차 시험 (2026-12-09, 총괄): P6 + 판단 사각지대 연결 v2 패치(judge.py link_stub_blind). main에 합치지 않음.
# 코드: ~/lf_run_1205/p6_plan2 (branch plan/blind-link-v2-test-20261209 = P6 + go_gate draft + /home/a/lf_blind_link/blind_link_v2_gated.patch)
# 설정: P6_04 세트 그대로(코너 overlay 없음, a_lat 0.05) -> 판단 변경만의 효과를 본다.
#   bash ~/lf_run_1205/tools/run_plan2.sh            v2 켬 (패치 기본값)
# 출발: run_p6.sh와 같다(wait_go). '준비완료 READY' 뒤 다른 터미널에서 bash ~/lf_run_1205/tools/go.sh, 정지 stop.sh, 끝은 Ctrl+C.
# 녹화: launch를 띄운 뒤 bash ~/lf_run_1205/tools/bag_plan2.sh  (-> P6_plan2_01, _02 ...)
unset DISPLAY
export LF_FAR_CONE=${LF_FAR_CONE-off}
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/lf_run_1205/p6/install/setup.bash
source ~/lf_run_1205/p6_plan2/install/setup.bash
P=$(ros2 pkg prefix line_follower)/share/line_follower/config
case "$P" in */p6_plan2/*) ;; *) echo "p6_plan2 설치본이 안 잡힘: $P (빌드 확인)"; exit 1 ;; esac
EXTRA=$P/competition.yaml,$P/real_board_a.yaml,$P/speed_max_0p25.yaml,$P/overlay_4th.yaml,$P/overlay_blackhat_tuned.yaml,$P/overlay_shake_skip.yaml,$P/overlay_speed_0p26.yaml
echo "[run_plan2] 판단 2단계(사각지대 연결 v2), 코드 $P"
bash ~/lf_run_1205/tools/kill_orphans.sh                # 지난 주행의 고아 planning/control 정리
trap 'bash ~/lf_run_1205/tools/kill_orphans.sh' EXIT   # 끝날 때도 (go_gate draft가 못 끄는 것)
ros2 launch line_follower robot.launch.py mode:=split wait_go:=true camera_calib:=calib_real_1208.yaml x_near:=0.350 extra_params:=$EXTRA "$@"
