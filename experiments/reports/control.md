# 제어 개발 보고서 — 2026-12-01

기준 커밋 `ba69707`, worktree `lead-control`. ROS 2 Jazzy, Gazebo, 기본 V10 인지와 기존 판단을 고정했다.

## 변경 및 회귀 검사

- 언덕 속도 제한은 인지 모듈과 같은 `level_pitch(node)`를 사용한다. 기존 시뮬레이터 기준 0.33°에 대한 정지 피치 변화량을 필터 피치에서 뺀다. 시뮬레이터 기본값에서는 이 변화량이 0이다.
- 열린 경로의 제동 여유를 `rule.open_path_margin`으로 설정한다. 기본 0.10 m, 실험 0.18 m. 종결점 T 제동과 곡률 제동은 기존 로직을 사용한다. 전방 0.18 m 직선 합성 경로에서 직전 0.10 m/s일 때 한 틱 이후 전진 명령이 0.112 → 0.080 m/s였다.
- 기존 121개와 추가 회귀 사례 4개를 검사했다. 시뮬레이터 정지 피치와 여러 경로·속도·±3° 경계 조건에서 기준 소스와 신설 제어의 명령 1,000/1,000쌍이 정확히 같았다.
- 예전 `track/a-follower`의 `148c038`은 짧은 경로 감속이 포함된 RPP 묶음으로 공식 1/3이었다. `67b1975`의 40° 회전·1.5 rad/s 제한은 도메인과 이전 파이프라인에서 카메라 공식 10/10, 119.99초였으며 잡음 오라클 공통 11맵에서 기준 2/11 → 4/11이었다. 추가 속도 계획은 4/11을 유지하며 공통 완주 3맵에서 52–58초씩 느렸다. 이번에는 짧은 경로에서 여유를 확보하는 아이디어만 가져왔다. [당시 보고서](codex-1.md)

## 약한 구간의 중심선 형상

`experiments/gt.npy`의 중심선을 1 cm 격자로 재표본화하고 길이 10 cm 현으로 방향을 구해 `sections.json`의 구간 안에서 방향 변화율을 계산했다.

| 구간 | 진행 범위 (m) | 곡률 중앙값 / p95 (1/m) | 해석 |
| --- | ---: | ---: | --- |
| S4 | 2.856–3.856 | 0.00 / 17.22 | 3.26 m 부근에서 급격히 꺾인다. lookahead가 코너 너머로 넘어가면서 코너를 자르는지 확인한다. |
| S11 | 11.217–12.557 | 6.54 / 9.11 | 반경 약 11 cm에 해당하는 곡률이 지속된다. 곡률 제동과 lookahead가 고리 내 오차에 관련된 후보다. |
| S14 | 14.596–15.576 | 0.00 / 0.00 | 중심선은 직선이다. 종점 접근 시 횡오차와 속도 변화, 정지 위치를 확인한다. |

## 검증 명령

```bash
PYTHONPATH=src/line_follower /home/rvlab/miniforge3/envs/lf_b_dl/bin/python -m pytest -q src/line_follower/test
/home/rvlab/miniforge3/envs/lf_b_dl/bin/python experiments/worlds/gen_tiles.py
sg docker -c 'LAB_NAME=lf_ctrl tools/lab_env.sh up && LAB_NAME=lf_ctrl tools/lab_env.sh build'
```

타일 벤치는 `lf_ctrl` 컨테이너에서 아래처럼 실행했다. DDS 탐색은 컨테이너 내부로 제한했다. 기준·정확도·속도 3개 설정에서 모두 타일에 해당하지 않는 공식 트랙 전용 `speed_profile`을 비우고 `finish_min_dist`를 8.0 m로 맞췄다. 정확도 후보는 lookahead 공식의 두 항을 `0.08 + 0.25*v`로 줄이고 `pid_kp=2.0`, `a_lat=0.20`, 열린 경로 여유 0.18 m를 쓴다. 속도 후보는 여기에 `v_max=0.28` m/s를 더한다.

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install_lab/line_follower_interfaces/share/line_follower_interfaces/local_setup.bash
export LAB_NAME=lf_ctrl BENCH_DOMAIN_BASE=50 ROS_DOMAIN_ID=55
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST LF_PARAMS=/ws/src/line_follower/config/rule.yaml
python3 experiments/bench.py experiments/worlds/suites/tiles60/maps/tile_04{0..9}.sdf \
  --jobs 2 --off 0.12 --limit 180 --follower experiments/user_base/run_split.py \
  --profile 'base=--params-file /ws/experiments/isaac/params/control_tiles_base.yaml' \
  --profile 'precision=--params-file /ws/experiments/isaac/params/control_tiles_precision.yaml' \
  --profile 'fast=--params-file /ws/experiments/isaac/params/control_tiles_fast.yaml' \
  --output experiments/results/control/tiles_40_49
```

공식 트랙 평가 계획은 타일 결과로 후보를 고른 뒤 최종 확인에만 사용하는 것이었다. 도달·정확도는 `sections.py score`를 사용한다. 아래 타일 주행의 시뮬레이터 랩타임은 벤치 텔레메트리에서 진행 0.02 m를 처음 넘은 시점부터 마지막 표본까지로 집계했다.

## 첫 타일 비교 결과 — ba69707 기준

| 설정 | 완주 | 평균 최고 진행률 | 주행별 횡오차 p95 중앙값 |
| --- | ---: | ---: | ---: |
| 기준 | 2/10 | 62.99% | 3.67 cm |
| 정확도 후보 | 0/10 | 35.30% | 6.90 cm |
| 속도 후보 | 0/10 | 35.80% | 9.95 cm |

각 비교의 Fisher 양측 p=0.474, 인프라 오류 0/30. 공통 완주가 없으므로 랩타임 비교는 성립하지 않는다. `tile_040`의 공통 진행 구간 0.10–5.55 m에서 평균 횡오차는 0.55 → 1.18 → 2.00 cm, 명령 각속도 절댓값 p95는 1.19 → 1.62 → 3.00 rad/s였다. 짧은 lookahead와 P 게인, 제동값을 같이 바꿨으므로 어떤 항이 원인인지 이 비교만으로 분리할 수 없다. 두 후보 모두 채택 보류. Gazebo 9개 패키지 빌드, 기존 자산 체크섬 12/12, 정적 정책 검사 6/6을 통과했다.

기준의 두 완주에서 시뮬레이터 랩타임은 `tile_043` 50.60초, `tile_046` 63.12초였다. 벤치의 벽시계 `lap_sec`는 각각 75.12초와 72.30초였다.

## 중단 시점과 남은 일

- 제어 변경과 타일 비교는 `5b46d97`에 두고, `a090dc8`로 `dev/two-track`을 병합했다. 위 30회는 모두 병합 전 `ba69707`의 인지·판단 설정에서 수행했다. 중단 요청 시 `docker top lf_ctrl`에는 Gazebo 또는 벤치 프로세스가 없었고, `docker stop -t 5 lf_ctrl` 후 컨테이너 상태가 `exited`였다. 원본 결과는 worktree의 `experiments/results/control/tiles_40_49/`에 있다.
- `LfPose.rest_pitch` 필드 추가는 승인됐으며 구현 전 중단했다. 단일 노드 제어에는 보정식이 연결돼 있다. 분리 노드 실물 경로에는 인지가 추정한 기준 피치를 기존 필드 뒤에 추가해 전달하고, 동일한 시뮬레이션 기준 피치에서 명령 동치를 다시 확인해야 한다.
- 병합 뒤 judge 속도 제한 연결 및 비교는 안 돌림. 현 인터페이스에서 `speed_limit`과 `mode`는 각각 `LocalPath` 메시지의 필드다. 남은 비교는 동일한 judge 설정에서 이 제한의 사용 여부만 바꾸고, S자 두 번째 코너의 횡오차와 진행률을 측정하는 것이다.
- 공식 트랙 Gazebo 최종 검증은 0회. S4·S11·S14 실제 주행 원인 판별, 14구간 정확도 28점 및 랩타임 단축 확인이 남았다. 정확도와 속도에는 최신 병합 기준의 새 짝 비교가 필요하다. 새 Gazebo·Isaac 실험은 시작하지 않았다.
