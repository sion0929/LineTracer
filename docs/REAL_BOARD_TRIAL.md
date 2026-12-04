# 실물 판 시험용 노이즈 필터 (2026-12-04)

Jetson 실차 시험용입니다. 새 옵션은 모두 **기본 꺼짐**입니다. 아무것도 켜지 않은 기본 실행은 main(e8e51267)과 같은 결과를 냅니다(4장).
사전 설정 A는 **통과 조건 평가 전**입니다. 수치는 단일 구현에서 나온 값이라 **미확인**입니다.

## 1. 들어 있는 것

| 항목 | 켜는 법 | 내용 |
|---|---|---|
| 실측 카메라 모델(기본) | 인자 없이 실행(기본 `calib_real_1205.yaml`, `x_near:=0.350`) | 12-05 체커보드 실측: fx 499.6 px, cx 318.1, cy 250.9, 왜곡 계수 5개, 높이 0.1141 m, 차축 앞 0.080 m, 장착 피치 +0.6805°(런타임 IMU가 차체 기울기를 더함), 롤 −0.006789 rad. 되돌리려면 `camera_calib:=calib_real_1204.yaml` |
| 사전 설정 A | `config/real_board_a.yaml` | V4 블랙햇에 넷을 더함: ① 얇은 자국 지우기 3칸(`rule.thin_open: 3`) ② 짧은·둥근·두꺼운 조각 지우기(`rule.comp_filter`) ③ 나무판 위에 25 % 미만만 걸친 조각 지우기(`rule.board_mask`, 가장자리 2.5 cm) ④ 시야 1.0 m(`x_far_flat: 1.0`) |
| 시야 0.8 m | `config/real_board_a_x08.yaml`을 A 뒤에 더함 | `x_far_flat: 0.8` |
| 처리 시간 로그 | `perf_log_every: 30` (A에 들어 있음) | 인지 1프레임 처리 시간을 30프레임마다 `perception_ms n=30 mean=… p95=… max=…`로 찍음 |

판단·제어 코드, 속도 설정, `competition.yaml`은 바꾸지 않았습니다. 대회 맵 정보는 쓰지 않습니다. 판 영역은 매 프레임 화면에서 나무색으로 찾습니다.

## 2. Jetson에서 받기와 실행

```bash
git fetch origin p/real-board-perception-20261204 && git checkout p/real-board-perception-20261204
colcon build --packages-select line_follower && source install/setup.bash
CFG=$(ros2 pkg prefix line_follower)/share/line_follower/config
# A (시야 1.0 m)
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1205.yaml x_near:=0.350 extra_params:=$CFG/real_board_a.yaml
# A + 시야 0.8 m
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1205.yaml x_near:=0.350 extra_params:=$CFG/real_board_a.yaml,$CFG/real_board_a_x08.yaml
# 대회 조합과 같이: competition.yaml을 앞에 둠(뒤 파일이 이김)
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1205.yaml x_near:=0.350 extra_params:=$CFG/competition.yaml,$CFG/real_board_a.yaml
```

- 끄는 법: `extra_params`를 빼면 인지 기본으로 돌아갑니다. 12-04 추정 모델로 되돌리려면 `camera_calib:=calib_real_1204.yaml`, 시야 거리를 바꾸지 않으려면 `x_near:=''`를 씁니다.
- 시작 로그 `settings:` 줄에서 `rule.thin_open=3`, `rule.comp_filter=True`, `rule.board_mask=True`, `x_far_flat=1.0`, `perf_log_every=30`을 확인합니다.
- 값을 바꿀 때는 `-p` 대신 overlay 파일을 `extra_params` 끝에 더합니다(R7 함정).

## 3. 기록·확인할 것

```bash
ros2 bag record -o real_board_a_<번호> /camera/image_raw /odom /imu /cmd_vel /lf/map /lf/path /lf/pose /lf/local_path /line_follower/debug
```

| 확인 항목 | 기준 |
|---|---|
| 인지 처리 시간 | 로그 `perception_ms`의 mean과 p95가 33 ms 안인지 (Jetson) |
| 판 밖으로 나가는지 | **로봇이 판 밖으로 나가면 안 됩니다.** 특히 출구 선 갈림에서 판 밖으로 이어지는 선을 따라가는지 봅니다 |
| 이음매 가짜 선 | `/line_follower/debug`, `/lf/map`에 20 cm 판 이음매나 판 밖 물체가 선으로 올라오는지 봅니다 |
| 놓침 | 먼 가로 테이프와 판 가장자리 테이프가 지도에 늦게 올라오는지 봅니다 |
| 완주·이탈 | 방향별 완주 여부와 이탈 위치 |

## 4. 검증 (PC, 모두 미확인)

실물 bag 4개, `segments.yaml` 주행 구간, 3프레임마다, 실측 카메라 모델:

| 조건 | 091531 | 102336 | teleop | cam |
|---|---|---|---|---|
| 기본: main과 이 가지의 프레임 마스크·지도 해시 | 같음 | 같음 | 같음 | 같음 |
| competition.yaml 조합: main과 해시 | 같음 | 같음 | 같음 | 같음 |
| 기본: 지도 선 칸 / 프레임당 조각 | 6725 / 7.6 | 7092 / 5.7 | 20237 / 7.8 | 20474 / 7.2 |
| A 1.0 m: 지도 선 칸 / 프레임당 조각 | 2788 / 1.0 | 3498 / 1.2 | 9578 / 1.8 | 8373 / 1.4 |
| A 0.8 m: 지도 선 칸 / 프레임당 조각 | 1817 / 0.8 | 2887 / 0.8 | 9649 / 1.0 | 7471 / 0.9 |
| 1프레임 ms 평균/p95, 기본 (PC 단독 실행) | 2.3/2.5 | 2.2/2.4 | 2.4/2.6 | 2.3/2.6 |
| 1프레임 ms 평균/p95, A 1.0 m | 7.3/7.8 | 6.6/8.3 | 8.7/12.8 | 7.4/8.4 |
| 1프레임 ms 평균/p95, A 0.8 m | 6.6/7.0 | 6.0/7.3 | 6.8/7.8 | 6.5/7.2 |

- **연구 스크립트(W3)와 같은지:** 실물 bag 3개, 10프레임마다 889프레임에서, 시야 1.3·1.0·0.8 m 모두 프레임 마스크가 100 % 일치합니다(`experiments/real_board_trial/parity_w3.py`).
  - teleop 프레임당 조각: 1.3 m 4.05, 1.0 m 2.30, 0.8 m 1.23
  - 연구 보고: +1c(1.3 m) 3.8, 1.0 m 2.1, 0.8 m 1.2
  - 차이는 프레임 고르는 범위(bag 전체 대 주행 구간)에서 옵니다(추정).
- **Isaac official_real 영상**(AB 503, BA 457프레임, 시뮬 카메라): 기본은 main과 해시가 같습니다. A는 오류 없이 돌고, 프레임당 조각은 기본 2.1/1.7, A 1.2/1.0입니다(AB/BA).
- **연구 단계 수치**(teleop, 지도를 official_real에 정합): 프레임당 조각 48.1 → 2.1, 테이프 검출 18.0 → 25.7 %, 가짜(> 5 cm) 57.8 → 40.1 %.
  - 단계마다 정합을 따로 해서 검출 증가가 부풀었을 수 있습니다. 고정 정합으로 다시 재는 중입니다.
- **지도 선 칸이 줄어든 까닭:** 먼 곳과 판 밖 잡음이 빠졌기 때문입니다. 대신 먼 테이프는 더 가까이 와서야 지도에 올라갑니다.

## 5. 재현

```bash
# bag과 segments.yaml을 experiments/real_board_trial/in/ 에 둠 (커밋 안 함)
PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/replay_bags.py \
  --label a --preset src/line_follower/config/real_board_a.yaml --out experiments/real_board_trial/out/a.json
# main 비교: git archive e8e51267 src/line_follower | tar -x -C experiments/real_board_trial/out/main_src
PYTHONPATH=experiments/real_board_trial/out/main_src/src/line_follower:experiments \
  python3 experiments/real_board_trial/replay_bags.py --label main --out experiments/real_board_trial/out/main.json
```
