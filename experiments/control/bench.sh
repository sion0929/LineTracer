#!/bin/bash
# Paired bench: judge + Python rule control (judge_py) vs judge + C++ local_path_controller (judge_cpp).
# usage (inside the lab container, /ws): experiments/control/bench.sh <out_dir> <repeat> <map...>
# env: JOBS (default 4, at most 7 per container), LF_PARAMS (default rule.yaml), PROFILES
#      (newline-separated 'name=args' entries replacing the default pair, e.g. a stall-injection
#      profile), FOLLOWER (default experiments/user_base/run_user.py; the perfect path:
#      experiments/oracle/run_oracle_local.py with ORACLE_LEVEL=1).
set -euo pipefail
OUT=$1; REP=$2; shift 2
if [ "${JOBS:-4}" -gt 7 ]; then echo "bench.sh: JOBS must be <= 7 per container" >&2; exit 2; fi
MAPS=()
for _ in $(seq "$REP"); do MAPS+=("$@"); done
: "${PROFILES:=judge_py=-p planner:=judge
judge_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml}"
ARGS=()
while IFS= read -r line; do [ -n "$line" ] && ARGS+=(--profile "$line"); done <<< "$PROFILES"
export LF_PARAMS=${LF_PARAMS:-/ws/src/line_follower/config/rule.yaml}
exec python3 experiments/bench.py "${MAPS[@]}" --follower "${FOLLOWER:-experiments/user_base/run_user.py}" "${ARGS[@]}" \
  --jobs "${JOBS:-4}" --off 0.12 --stall 20 --limit 400 --startup 60 --output "$OUT"
