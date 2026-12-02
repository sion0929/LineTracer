# 폐루프 진단 로그

판단이 만든 경로와 제어가 실제로 사용한 입력·명령을 함께 기록한다. 단일 `follower_node`와 분리 실행의 `planning_node`, `control_node`에서 `LF_CONTROL_LOG`를 설정하면 켜진다. 기본값은 비활성이며 진단 디렉터리나 파일에 접근하지 않는다.

## 실행 및 조회

ROS 실행 환경에서 실행마다 새 경로를 지정한다.

```bash
LF_CONTROL_LOG=/tmp/lf-closed-loop-01 ros2 launch line_follower line_follower.launch.py
LF_CONTROL_LOG=/tmp/lf-closed-loop-02 ros2 launch line_follower split.launch.py
```

Isaac 랩 실행에서는 호스트의 `LF_CONTROL_LOG`를 `docker exec -e`로 전달한다. 아래 예시는 호스트 체크아웃이 랩의 `/ws`에 마운트된 경우다. 단일 노드로 실행할 때는 `--run-user`를 쓴다.

```bash
LF_CONTROL_LOG=/ws/experiments/results/diag_01/closed_loop \
  bash experiments/isaac/run_isaac_drive.sh --map official --run-split \
    --out experiments/results/diag_01

python3 experiments/eval/closed_loop_log_tool.py experiments/results/diag_01/closed_loop \
  --at 30.0 --window 0.5
```

`--at`의 단위는 노드의 ROS 시계 초다. `--relative`를 쓰면 보존된 첫 제어 틱을 0초로 본다. 출력의 `path_stamp_ns`를 판단 청크의 같은 필드와 비교하면 그 제어 틱이 참조한 경로 갱신을 찾을 수 있다. 분리 실행에서 이 값은 `LinePath.header.stamp`다. 단일 노드에서는 해당 카메라 프레임의 타임스탬프를 쓴다. 아직 경로를 받은 적이 없는 제어 틱은 `-1`이다.

## 기록 형식

- `planning/chunk_*.npz`에는 갱신 시각, 경로 타임스탬프, odom 자세와 경로점, 종료 상태 `open/t/len`, 종점 좌표, 플래너 설정값과 모드가 들어 있다. JudgePlanner가 로컬 경로를 만들면 기존의 `vision_tracking` 또는 `memory_tracking` 모드를 기록한다. 그 외에는 현재 경로 상태에 따라 `map_tracking`, `short_path`, `curve_recovery`를 기록한다.
- `control/chunk_*.npz`에는 틱 시각, 참조 경로 타임스탬프, 사용한 odom 자세, 프루닝 후 점 개수와 점 사이 총길이, 종료 상태, base_link 기준 실제 lookahead 목표, 적용 `dt`, 발행한 `v/w`, 누적 blind distance가 들어 있다. 상태는 `tracking`, `search_creep`, `search_turn`, `sharp_turn`, `finish`, `start_wait`, `no_pose`다. `n_points`가 0 또는 1이면 짧은 경로가 탐색을 유발한 틱이며, 조회 도구는 `short_path`를 함께 표시한다. 경로를 소비하지 않은 틱의 점 개수는 `-1`이다. 해당 없는 수치에는 NaN을 쓰며, `no_pose`에서 NaN 명령은 발행이 없었다는 뜻이다.
- `line_follower.closed_loop_log.load_chunks(run, stream)`은 청크를 기록 순서대로 읽는다. 각 청크의 `rows`는 구조화 배열이다. 판단 행 `i`의 경로는 `points_odom[offsets[i]:offsets[i+1]]`이다.
- 스트림마다 256행씩 저장하고 최근 64청크를 보존한다. 제어 50 Hz에서 16,384행은 약 5분 28초다. 판단 기록은 갱신당 최대 512점을 저장하고 원래 점 개수는 `n_points`에 남긴다. 완성 청크 전체의 최대 크기는 실행당 약 142 MiB이며, 쓰는 동안 스트림마다 임시 청크 한 개가 추가될 수 있다. 정상 종료 시 남은 행을 저장한다. 강제 종료 직전의 미완성 청크는 유실될 수 있다. 기존 스트림 디렉터리가 있거나 쓰기에 실패하면 해당 스트림을 끄고 경고를 남긴다.

## CPU 검증

```bash
PY=~/miniforge3/envs/lf_b_dl/bin/python
nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "$PY" \
  experiments/eval/control_step_replay.py \
  experiments/planning_logs/V3-NearRule640Hill/{0008_decoy_0007,0066_decoy_0065}/perception_log \
  --baseline 0c1089f --out /tmp/c05-closed-loop-replay-verified

nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=src/line_follower \
  "$PY" -m pytest -q src/line_follower/test

nice -n 19 env OPENBLAS_NUM_THREADS=1 "$PY" experiments/eval/closed_loop_log_tool.py \
  /tmp/c05-closed-loop-replay-verified/01_0066_decoy_0065 \
  --relative --at 20.0 --window 0.06

nice -n 19 bash -n experiments/isaac/run_isaac_drive.sh
```

기준 `0c1089f`의 제어 루프와 RuleController를 불러와 OFF 및 ON과 비교했다. 기록된 BEV·odom·경사 입력으로 판단 경로를 한 번 만들고 세 루프에 같은 시각과 경로를 공급했다. 각 루프는 자체 직전 명령을 그대로 다음 틱에 사용했다. 카메라 프레임당 제어 한 틱을 실행했다.

| 기록 입력 | 비교 틱 | tracking | sharp_turn | search_creep |
|---|---:|---:|---:|---:|
| decoy_0007 | 1,728 | 1,675 | 53 | 0 |
| decoy_0065 | 1,921 | 1,862 | 56 | 3 |
| 합계 | 3,649 | 3,537 | 109 | 3 |

세 루프의 `(v, w)`가 **3,649/3,649 비트 일치**했다. ON의 저장 청크에서 다시 읽은 값도 기준과 전부 일치했다. 저장 행 수는 판단 3,649개, 제어 3,649개였다. 타임라인 CLI는 19.966667초, 20.000000초, 20.033333초의 세 틱을 출력했다.

pytest는 **197개 통과**, anyio의 pytest API 폐기 예정 경고 1개였다. 추가 테스트는 OFF 파일 접근, 청크 보존 한도, 경로 스냅샷, 시작 대기·짧은 경로·탐색 전진·탐색 회전·급회전·추종·종료 시의 기록 내용을 검사한다. `bash -n`도 통과했다. ROS/DDS, Isaac, Docker 및 실물 주행은 안 돌림. 활성화 시 디스크 쓰기가 포함된 ROS 콜백 지연도 안 측정함.
