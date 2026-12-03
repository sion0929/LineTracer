#!/usr/bin/env bash
# Run several Gazebo line-follower drives in parallel, each isolated by ROS_DOMAIN_ID
# and GZ_PARTITION, at a chosen real-time factor.
#
#   experiments/eval/run_gazebo_parallel.sh --out logs/par --jobs 4 --runs 8 --rtf 0
#
# Every run gets its own log folder (<out>/run_<idx>/) and its own process group, so a
# finished run (or one that hits --duration) is torn down without touching the others.

set -uo pipefail

JOBS=4
RUNS=8
RTF=0
MODE=split
DELAY=4.0
DURATION=45
PARAMS=""
OUT=""

usage() {
    cat <<'EOF'
Usage: run_gazebo_parallel.sh --out DIR [options]

Options:
  --jobs N          number of Gazebo workers running at once (default: 4)
  --runs M          total number of drives (default: 8)
  --rtf R           Gazebo real-time factor (default: 0 = uncapped max speed;
                    4.0 = 4x, 1.0 = real time)
  --mode split|single   split.launch.py or line_follower.launch.py (default: split)
  --start-delay S   follower start delay passed to the launch file (default: 4.0)
  --duration SEC    max wall-clock seconds per worker (default: 45)
  --params FILE     parameter YAML passed as params_file:= / params:=
  --out DIR         folder for per-run logs (required)
  --help, -h        show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --jobs) JOBS="$2"; shift 2 ;;
        --runs) RUNS="$2"; shift 2 ;;
        --rtf) RTF="$2"; shift 2 ;;
        --mode) MODE="$2"; shift 2 ;;
        --start-delay) DELAY="$2"; shift 2 ;;
        --duration) DURATION="$2"; shift 2 ;;
        --params) PARAMS="$2"; shift 2 ;;
        --out) OUT="$2"; shift 2 ;;
        --help|-h) usage; exit 0 ;;
        *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

if ! command -v ros2 >/dev/null 2>&1; then
    echo "ros2 not found. Run this inside rp/ros2:jazzy-lab or source the ROS 2 environment." >&2
    exit 2
fi
if ! command -v gz >/dev/null 2>&1; then
    echo "gz not found. Run this inside rp/ros2:jazzy-lab or install Gazebo." >&2
    exit 2
fi
if [[ -z "$OUT" ]]; then
    echo "--out DIR is required" >&2
    usage >&2
    exit 2
fi
if [[ "$MODE" != split && "$MODE" != single ]]; then
    echo "--mode must be 'split' or 'single'" >&2
    exit 2
fi

mkdir -p "$OUT"

declare -A SLOT_PID=()

start_run() {
    local idx="$1" slot="$2"
    local dir="$OUT/run_${idx}"
    local log="$dir/run.log"
    mkdir -p "$dir"

    export ROS_DOMAIN_ID=$((70 + slot))
    export GZ_PARTITION="lf_par_${slot}_$$"

    local launch_file
    if [[ "$MODE" == split ]]; then
        launch_file="split.launch.py"
    else
        launch_file="line_follower.launch.py"
    fi

    local -a cmd=(ros2 launch line_follower "$launch_file"
                  gui:=false "rtf:=$RTF" "start_delay:=$DELAY")
    if [[ -n "$PARAMS" ]]; then
        if [[ "$MODE" == split ]]; then
            cmd+=("params_file:=$PARAMS")
        else
            cmd+=("params:=$PARAMS")
        fi
    fi

    setsid "${cmd[@]}" >"$log" 2>&1 &
    local pid=$!
    local start now
    start=$(date +%s)

    while kill -0 "$pid" 2>/dev/null; do
        if grep -q "reached finish" "$log" 2>/dev/null; then
            echo "run ${idx} (slot ${slot}): reached finish" >&2
            break
        fi
        now=$(date +%s)
        if (( now - start >= DURATION )); then
            echo "run ${idx} (slot ${slot}): timeout after ${DURATION}s" >&2
            break
        fi
        sleep 1
    done

    kill -TERM -- "-$pid" 2>/dev/null || true
    sleep 1
    kill -KILL -- "-$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
}

echo "Launching ${RUNS} run(s), ${JOBS} at a time, mode=${MODE}, rtf=${RTF}, out=${OUT}"

for ((i = 0; i < RUNS; i++)); do
    slot=$((i % JOBS))
    prev="${SLOT_PID[$slot]:-}"
    if [[ -n "$prev" ]]; then
        wait "$prev" 2>/dev/null || true
    fi
    start_run "$i" "$slot" &
    SLOT_PID[$slot]=$!
done

for slot in "${!SLOT_PID[@]}"; do
    wait "${SLOT_PID[$slot]}" 2>/dev/null || true
done

echo
printf '%-5s %-5s %-8s %-8s %s\n' "run" "slot" "finish" "errors" "log"
for ((i = 0; i < RUNS; i++)); do
    slot=$((i % JOBS))
    log="$OUT/run_${i}/run.log"
    if [[ -f "$log" ]]; then
        finish=no
        grep -q "reached finish" "$log" && finish=yes
        errors=$(grep -ci "error" "$log" 2>/dev/null || true)
        printf '%-5s %-5s %-8s %-8s %s\n' "$i" "$slot" "$finish" "${errors:-0}" "$log"
    else
        printf '%-5s %-5s %-8s %-8s %s\n' "$i" "$slot" "no-log" "-" "$log"
    fi
done
