# 실물 판 시험용 노이즈 필터 + 판단 제안 fork_deadend (2026-12-04)

Jetson 실차 시험용입니다. 새 옵션은 모두 **기본 꺼짐**입니다. 아무것도 켜지 않은 기본 실행은 main(e8e51267)과 같은 결과를 냅니다(4장).
사전 설정 A는 **통과 조건 평가 전**입니다. 수치는 단일 구현에서 나온 값이라 **미확인**입니다.

## 1. 들어 있는 것

| 항목 | 켜는 법 | 내용 |
|---|---|---|
| 실측 카메라 모델 | `camera_calib:=calib_real_1204.yaml x_near:=0.350` | fx 541 px, 카메라 높이 0.113 m, 차축 앞 0.080 m, 피치 +1.213°. 체커보드 보정 전 추정값(`config/calib_real_1204.yaml`) |
| 사전 설정 A | `config/real_board_a.yaml` | V4 블랙햇에 넷을 더함: ① 얇은 자국 지우기 3칸(`rule.thin_open: 3`) ② 짧은·둥근·두꺼운 조각 지우기(`rule.comp_filter`) ③ 나무판 위에 25 % 미만만 걸친 조각 지우기(`rule.board_mask`, 가장자리 2.5 cm) ④ 시야 1.0 m(`x_far_flat: 1.0`) |
| 시야 0.8 m | `config/real_board_a_x08.yaml`을 A 뒤에 더함 | `x_far_flat: 0.8` |
| 처리 시간 로그 | `perf_log_every: 30` (A에 들어 있음) | 인지 1프레임 처리 시간을 30프레임마다 `perception_ms n=30 mean=… p95=… max=…`로 찍음 |
| 인지 범위만 거르기 | `rule.roi_crop: true` (A에 들어 있음) | 위 ①–③을 본 영역(차축 앞 0.35 m–먼 끝, 카메라 사다리꼴)의 사각형 + 16칸(8 cm) 여유 안에서만 돌림. 결과 마스크는 끈 것과 같음(4장) |
| 가벼운 A (lite) | `config/real_board_a_lite.yaml`을 A 뒤에 더함 | `rule.board_every: 3`: 판 영역을 3프레임마다 한 번만 새로 구하고 그 사이는 앞 값을 씀 |
| **판단 쪽 제안** `fork_deadend` | `config/real_board_fork.yaml`을 끝에 더함 | 5장. 폐루프 확인 전 |

판단·제어 코드, 속도 설정, `competition.yaml`은 바꾸지 않았습니다. 대회 맵 정보는 쓰지 않습니다. 판 영역은 매 프레임 화면에서 나무색으로 찾습니다.

## 2. Jetson에서 받기와 실행

```bash
git fetch origin p/real-board-perception-20261204 && git checkout p/real-board-perception-20261204
colcon build --packages-select line_follower && source install/setup.bash
CFG=$(ros2 pkg prefix line_follower)/share/line_follower/config
# A (시야 1.0 m)
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1204.yaml x_near:=0.350 extra_params:=$CFG/real_board_a.yaml
# A + 시야 0.8 m
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1204.yaml x_near:=0.350 extra_params:=$CFG/real_board_a.yaml,$CFG/real_board_a_x08.yaml
# 대회 조합과 같이: competition.yaml을 앞에 둠(뒤 파일이 이김)
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1204.yaml x_near:=0.350 extra_params:=$CFG/competition.yaml,$CFG/real_board_a.yaml
# 가벼운 A (lite): Jetson 인지 시간이 넘칠 때
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1204.yaml x_near:=0.350 extra_params:=$CFG/competition.yaml,$CFG/real_board_a.yaml,$CFG/real_board_a_lite.yaml
# 판단 제안 fork_deadend까지 켬 (판단은 judge, 맨 끝에 둠)
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1204.yaml x_near:=0.350 extra_params:=$CFG/competition.yaml,$CFG/real_board_a.yaml,$CFG/real_board_fork.yaml
```

**lite로 바꾸는 기준:** Jetson 로그 `perception_ms`의 **평균이 25 ms를 넘거나 p95가 33 ms를 넘으면 lite**를 씁니다.
- 이 로그는 **인지만** 잽니다(`PerceptionStage.process`, 영상 받기·왜곡 펴기·마스크·지도 갱신).
- 단일 노드에서는 같은 카메라 콜백 안에서 인지 다음에 판단(`replan`)이 돕니다. 판단 시간은 따로 찍지 않습니다.
- 그래서 프레임 하나에 쓰는 실제 시간은 로그 값 + 판단 시간입니다. 판단 시간은 6장 표(PC 값)를 참고합니다.

- 끄는 법: `extra_params`, `camera_calib`, `x_near`를 빼고 실행하면 main과 같습니다.
- 시작 로그 `settings:` 줄에서 `rule.thin_open=3`, `rule.comp_filter=True`, `rule.board_mask=True`, `rule.roi_crop=True`, `x_far_flat=1.0`, `perf_log_every=30`을 확인합니다. lite면 `rule.board_every=3`도 확인합니다. planner는 시작 로그에 찍히지 않으므로 fork_deadend는 `ros2 param get /follower_node planner`가 `judge:fork_deadend`인지로 확인합니다.
- 값을 바꿀 때는 `-p` 대신 overlay 파일을 `extra_params` 끝에 더합니다(R7 함정).

## 3. 기록·확인할 것

```bash
ros2 bag record -o real_board_a_<번호> /camera/image_raw /odom /imu /cmd_vel /lf/map /lf/path /lf/pose /lf/local_path /line_follower/debug
```

| 확인 항목 | 기준 |
|---|---|
| 인지 처리 시간 | 로그 `perception_ms`의 mean ≤ 25 ms, p95 ≤ 33 ms인지 (Jetson). 넘으면 lite |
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

(위 1프레임 ms는 ROI·벡터화 전 코드로 잰 값입니다. 지금 코드의 단계별 시간은 6장.)

같은 프레임에서 최종 마스크 비교(기준 = A에서 ROI만 끈 것, 주행 구간 3프레임마다, `compare_masks.py`):

| bag (프레임) | A(ROI 켬): 같은 프레임 / IoU / 조각 차이 | lite: 같은 프레임 / IoU / 프레임당 조각(기준) / 조각 차이 평균·최대 |
|---|---|---|
| 091531 (145) | 145/145 / 1.000 / 0 | 143/145 / 0.997 / 0.97 (0.97) / 0.02·2 |
| 102336 (310) | 310/310 / 1.000 / 0 | 252/310 / 0.963 / 1.40 (1.19) / 0.23·4 |
| teleop (1184) | 1184/1184 / 1.000 / 0 | 1116/1184 / 0.993 / 1.82 (1.76) / 0.07·4 |
| cam (1463) | 1463/1463 / 1.000 / 0 | 1387/1463 / 0.990 / 1.47 (1.41) / 0.07·4 |

- ROI는 결과를 바꾸지 않습니다. 시간만 줄입니다.
- lite는 판 영역이 최대 2프레임 늦어서 마스크가 조금 달라집니다. 102336(제자리 원 돌기가 있는 bag)에서 가장 많이 달라집니다(같은 프레임 81 %, 조각 +0.21).

- **연구 스크립트(W3)와 같은지:** 실물 bag 3개, 10프레임마다 889프레임에서, 시야 1.3·1.0·0.8 m 모두 프레임 마스크가 100 % 일치합니다(`experiments/real_board_trial/parity_w3.py`).
  - teleop 프레임당 조각: 1.3 m 4.05, 1.0 m 2.30, 0.8 m 1.23
  - 연구 보고: +1c(1.3 m) 3.8, 1.0 m 2.1, 0.8 m 1.2
  - 차이는 프레임 고르는 범위(bag 전체 대 주행 구간)에서 옵니다(추정).
- **Isaac official_real 영상**(AB 503, BA 457프레임, 시뮬 카메라): 기본은 main과 해시가 같습니다. A는 오류 없이 돌고, 프레임당 조각은 기본 2.1/1.7, A 1.2/1.0입니다(AB/BA).
- **연구 단계 수치**(teleop, 지도를 official_real에 정합): 프레임당 조각 48.1 → 2.1, 테이프 검출 18.0 → 25.7 %, 가짜(> 5 cm) 57.8 → 40.1 %.
  - 단계마다 정합을 따로 해서 검출 증가가 부풀었을 수 있습니다. 고정 정합으로 다시 재는 중입니다.
- **지도 선 칸이 줄어든 까닭:** 먼 곳과 판 밖 잡음이 빠졌기 때문입니다. 대신 먼 테이프는 더 가까이 와서야 지도에 올라갑니다.

## 5. 판단 쪽 제안: `fork_deadend` (기본 꺼짐, 폐루프 확인 전)

인지가 아니라 **판단(judge) 쪽 제안**입니다. 판단 팀의 judge 위에 옵션 하나만 더했고, 끄면 판단은 main과 같습니다.

- **하는 일:** 경로 앞 0.85 m 안에 갈림이 있으면, 주행 중 만든 지도에서 각 가지를 1.2 m까지 따라가 봅니다.
  - 지금 고른 가지(가장 곧은 가지)가 0.75 m 안에서 끝나고, 다른 가지가 0.10 m 이상 더 길면 다른 가지로 바꿉니다.
  - 곧게 지나가기(`straight_through`)에서도 곧은 팔이 짧게 끝나면 그 팔을 건너뜁니다.
- **맵 사전 정보를 쓰지 않습니다.** 선 위치, 판 크기, 출구 위치를 입력하지 않습니다.
- **갈림 근처에서만 바뀝니다.** official_real에서는 출구 갈림(약 7.36 m) 근처입니다. 다른 곳에서는 갈림 검사(`_fork_near`)만 돌고 경로는 그대로입니다.
- **켜기:** `extra_params` 끝에 `$CFG/real_board_fork.yaml`(`planner: judge:fork_deadend`)을 더합니다. judge 판단을 고르므로 `competition.yaml`과 같이 씁니다.
- **끄기:** 그 파일을 빼면 됩니다.
- 여기에 넣지 않은 것: `fork_edge`(판 가장자리), `fork_turn`(사전 방향), `end_extend`. 이 PR의 judge는 이 토큰들을 받으면 오류를 냅니다.

재생 결과(Isaac에 기록된 V4 주행을 이 가지의 judge로 다시 돌림, open loop, 갈림 닿기 전 마지막 계획을 셈):

| 맵 | 방향 | judge(V4) | + fork_deadend |
|---|---|---|---|
| official_real | A→B | 꺾임 0/8 | **꺾임 8/8** |
| official_real | B→A | 꺾임 1/8 (늦은 결정 6) | **꺾임 8/8** (늦은 결정 0) |
| official (회귀 8회) | 짧은 경로 / 잘못 이음 / events / 뒤 시작 / T 시각 / 완주 | 0.04331 / 0.06849 / 5.0 / 0.0 / 64.271 s / 8/8 | 0.04325 / 0.06849 / 5.0 / 0.0 / 64.275 s / 8/8 |

- B→A 도착 T: 두 설정이 같습니다(재생 311행 중 T 팔에 붙은 경로 310행). 도착 T 문제는 fork_deadend 전부터 있던 것이고, fork_deadend가 바꾸지 않습니다.
- 경로 다시 만들기(`n_fork_deadend`)는 official 1회에 평균 33.5번입니다. 갈림 근처 프레임마다 다시 만듭니다.
- 2.12 작업의 같은 재생(V4 16회, 공식 V4 8회)과 수치가 같습니다. 그 작업의 다른 갈래(CAND)는 이 PR에 없는 `cross_straight` 옵션이 필요해서 돌리지 않았습니다.
- **폐루프(실제 주행) 확인 전입니다.**

**실차 확인 항목**
- 출구 갈림에서 꺾는지, 판 밖으로 이어지는 출구 선으로 가지 않는지 봅니다.
- 도착 T에서 이상하게 움직이는지 봅니다(T 팔로 가거나, 멈추지 않거나, 되돌아가거나).
- 갈림이 아닌 곳에서 경로가 흔들리는지 봅니다(`/lf/path`).

## 6. 처리 시간 (PC i7-10700, 1코어 고정, 모두 미확인)

실물 bag 2개(teleop, cam) 600프레임, 단계별 ms 평균/p95 (`stage_times.py`, `taskset -c 2`):

| 단계 | 연구 코드(W3 반복문, BEV 전체) | 이 가지, ROI 끔 | A (ROI 켬) | lite (판 영역 1/3) |
|---|---|---|---|---|
| 블랙햇 | 0.79/0.86 | 0.79/0.87 | 0.78/0.83 | 0.77/0.84 |
| 얇은 자국 | 0.02/0.03 | 0.02/0.03 | 0.05/0.06 | 0.05/0.06 |
| 조각 거르기 | 0.90/1.65 | 0.54/0.82 | 0.44/0.72 | 0.43/0.71 |
| 판 영역 | 4.74/5.27 | 4.75/5.24 | 3.23/3.53 | 1.25/3.49 |
| 지도 갱신 | 0.37/0.43 | 0.37/0.45 | 0.36/0.40 | 0.36/0.39 |
| **합계** | **6.83/8.14** | **6.47/7.28** | **4.86/5.37** | **2.87/5.20** |

- 판단 `fork_deadend` 갈림 검사(`_fork_guard`, 그린 갈림 지도): 갈림 있을 때 4.62/4.95 ms, 없을 때 0.26/0.29 ms.
- A의 시간 구성(cProfile): cv2 71.5 %, NumPy 12.9 %, Python 15.6 %. 큰 호출은 `medianBlur` 2.05 ms, `warpPerspective` 0.89 ms(회색·컬러 두 번), `board_keep` Python 0.28 ms, `connectedComponentsWithStats` 0.25 ms입니다.
- Jetson Orin Nano 한 코어는 이 PC보다 2.5–3.5배 느리다고 봅니다(추정). 그러면 A 인지는 약 12–17 ms, 갈림 근처 판단은 약 12–16 ms 더해질 수 있습니다(추정). 실제 값은 Jetson 로그로 확인합니다.

![단계 시간, lite 마스크 일치, fork_deadend 재생](../experiments/real_board_trial/real_board_weight.png)

## 7. 재현

```bash
# bag과 segments.yaml을 experiments/real_board_trial/in/ 에 둠 (커밋 안 함)
PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/replay_bags.py \
  --label a --preset src/line_follower/config/real_board_a.yaml --out experiments/real_board_trial/out/a.json
# main 비교: git archive e8e51267 src/line_follower | tar -x -C experiments/real_board_trial/out/main_src
PYTHONPATH=experiments/real_board_trial/out/main_src/src/line_follower:experiments \
  python3 experiments/real_board_trial/replay_bags.py --label main --out experiments/real_board_trial/out/main.json
# ROI·lite 같은 프레임 마스크 비교
PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/compare_masks.py --out experiments/real_board_trial/out/compare_masks.json
# 단계별 시간 (1코어)
taskset -c 2 env PYTHONPATH=src/line_follower:experiments python3 experiments/real_board_trial/stage_times.py
```

fork_deadend 재생은 2.12 출구 갈림 작업의 재생 도구(`experiments/exit_branch/tools/exit_eval_multi.py`, 이 PR에 없음)를 이 가지 코드로 돌렸습니다. 갈래 V4, 설정 `base`·`fork_deadend`. 요약은 `experiments/real_board_trial/fork_replay.json`.
