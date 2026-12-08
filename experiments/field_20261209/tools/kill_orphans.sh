#!/bin/bash
# go_gate draft(wait_go)는 Ctrl+C로 끌 때 먼저 오류로 죽어서, 자기가 띄운 planning_node/control_node가 고아로 남는다.
# 남은 control_node는 /cmd_vel을 계속 보내므로 다음 launch에서 GO 전에 로봇이 움직일 수 있다. 주행 전후에 이것으로 정리한다.
PAT='lib/line_follower/(planning_node|control_node)|ros2 run line_follower (planning_node|control_node)'
if pgrep -f "$PAT" >/dev/null; then
  echo "[kill_orphans] 남은 planning/control 노드 정리: $(pgrep -f "$PAT" | tr '\n' ' ')"
  pkill -INT -f "$PAT"; sleep 2
  pkill -TERM -f "$PAT"; sleep 1
  pkill -KILL -f "$PAT"
fi
exit 0
