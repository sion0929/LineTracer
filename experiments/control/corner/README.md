# 코너 속도 최적화 (제어, 2026-12-09)

목표: 직진 최고 속도(0.26 m/s, 바퀴 한계)는 그대로 두고, **추종 성능을 떨어뜨리지 않으면서 코너를 빠르게** 돈다.
인지·판단 코드는 건드리지 않았다. 결과물은 기본값을 바꾸지 않는 opt-in overlay 3개와, 이 폴더의 평가 도구다.

## 결론 (시뮬, 실차 안 돌림)

P6_04(2026-12-08 22:50 완주 랩) 기준. 시드 10회씩 짝지어 비교했고 160회 모두 완주했다.

| 설정 | overlay | 랩 (bag 경로 모드) | 차축 오차 평균 / 최대 | 2 cm 넘는 구간 |
|---|---|---|---|---|
| 기준 P6_04 | – | 100.3 s | 1.26 / 5.4 cm | 0/140 |
| ① pivot, 모든 코너 | (검토용) | 83.9 s | 1.40 / 5.7 cm | 3/140 (p 0.25) |
| ① pivot, 날카로운 코너만 (+ 나머지 코너 `a_lat` 0.15) | `overlay_corner_pivot.yaml` | 79.7 s | 1.25 / 6.2 cm | 0/140 |
| (참고) `a_lat` 0.15만 | – | 78.1 s | 1.31 / 5.6 cm | 1/140 |
| ② `a_lat` 0.10 | `overlay_corner_fast_1_alat010.yaml` | 83.7 s | 1.28 / 5.6 cm | 2/140 (p 0.50) |
| **② `a_lat` 0.12 + `speed_law: seg`** | **`overlay_corner_fast_2_alat012_seg.yaml`** | **78.0 s (−22 %)** | **1.29 / 5.5 cm** | **0/140** |
| ② `a_lat` 0.15 + `seg` | (검토용) | 76.3 s | 1.33 / 5.4 cm | 1/140 |

정답선 경로 모드(깨끗한 경로 + 1 cm 잡음)도 순위가 같다. 기준 104.5 s, ② 2단계 76.7 s(0/140), ① 날카로운 코너만 79.9 s(0/140).

- **바퀴 한계:** |v| + 0.1435·|w| ≤ 0.26 m/s 때문에 0.26 m/s로 90° 코너를 도는 것은 불가능하다.
  - 반지름 R인 호의 최고 속도는 0.26 / (1 + 0.1435/R)이다. R 5 cm이면 0.067 m/s, 10 cm이면 0.106 m/s.
  - 차축 중심은 코너를 약 0.41·R만큼 안쪽으로 자른다.
  - 제자리 선회는 최대 1.8 rad/s라 90°에 약 0.9 s 걸린다.
- **기준이 잃는 시간:** 기준은 `a_lat` 0.05라 코너마다 0.06 m/s 근처로 오래 기어간다. 13.9 m를 실제 직진 속도 0.246 m/s로만 달리면 약 56 s이니, 기준 100 s와의 차이 약 44 s가 코너 감속과 가감속에서 나온다.
- **② (속도를 유지하고 더 빨리 돈다):** `a_lat`를 올리면 코너 속도가 바퀴 한계까지 올라간다. 바깥 바퀴는 0.26에 머물고 안쪽 바퀴만 줄어드는 셈이다. `seg`는 직진에서 경로가 mm 단위로 흔들릴 때 생기는 헛감속을 없앤다.
- **① (코너를 나눠 정지 → 제자리 선회 → 직진):** 코너마다 정지와 재출발이 들어가 선회 한 번에 약 1.6 s를 더 쓴다. 그래서 ②보다 느리다.
  - 기존 `vertex_turn: pivot`을 그대로 쓰면 둥근 코너에서 두 다리의 교점(선 밖)까지 가서 돈다. `vertex_stop_off` 0이면 선회 지점이 선에서 3.7–5.6 cm 벗어난다. −0.04로 하면 0.4–2.4 cm이다.
  - 실제 판단 경로에서 꼭짓점 검출이 되는 코너는 12개 중 약 4개다(`vertex_chord` 0.12면 8개). 모든 코너를 pivot으로 돌면 오차가 커진다.
  - **pivot 자체의 효과:** "날카로운 코너만" 79.7 s의 대부분은 나머지 코너에 같이 넣은 `a_lat` 0.15 덕분이다(`a_lat` 0.15만 쓰면 78.1 s). pivot을 더하면 약 1.6 s 느려지는 대신, 2 cm 넘는 구간이 1→0(bag 모드), 2→0(정답선 모드)으로 준다.
- **실차 근거 (제한적):** 완주 랩 3개(V3_06, p5_pp7_06, P6_04)의 60–130° 코너 36개를 봤다.
  - 코너 평균 속도 0.10–0.13 m/s(20개)의 코너 최대 오차 평균은 2.67 cm로, 0.10 m/s 미만(15개)의 2.45 cm보다 약간 크다. 상관은 0.08이다.
  - 0.13 m/s를 넘는 실차 코너는 1개뿐이라, 그보다 빠른 코너는 실차 근거가 없다.
  - ssd_02는 정답 경로 추출이 실패해서(정답선 13.47 m 대 주행 14.91 m) 뺐다.

## 실차 시험 순서 (제안)

1. P6_04 세트 뒤에 `overlay_corner_fast_1_alat010.yaml`을 붙여 감독하에 1회 주행한다.
2. 문제가 없으면 `overlay_corner_fast_2_alat012_seg.yaml`로 바꿔 주행한다.
3. 중단 기준: 코너에서 선을 약 5 cm 넘게 벗어남, 제자리 헛돌기, 코너를 놓침.
4. 주행할 때마다 `~/bag.sh`로 녹화한다. 녹화본은 이 폴더 도구로 시뮬 예측과 비교할 수 있다(`validate.py`).

로봇 설치본(`~/lf_run_1205/p6`)은 이 브랜치의 기준 커밋과 코드가 같다(이 브랜치는 패키지 코드를 바꾸지 않음). 새 overlay 파일만 그 설치본에 없으므로, `extra_params`에 이 작업 폴더의 절대경로를 준다. `robot.launch.py`는 `os.path.isfile`로 확인하므로 절대경로가 그대로 동작한다.

```bash
P=$(ros2 pkg prefix line_follower)/share/line_follower/config          # P6 설치본 (기존 overlay)
C=/home/a/orca/workspaces/LineTracer/제어/src/line_follower/config     # 이 브랜치 (새 overlay)
ros2 launch line_follower robot.launch.py mode:=split extra_params:=$P/competition.yaml,$P/real_board_a.yaml,\
$P/speed_max_0p25.yaml,$P/overlay_4th.yaml,$P/overlay_shake_skip.yaml,$P/overlay_speed_0p26.yaml,\
$C/overlay_corner_fast_1_alat010.yaml
# 2단계: 마지막 파일을 $C/overlay_corner_fast_2_alat012_seg.yaml 로 바꾼다
```

## 도구 (이 폴더, 패키지 밖: 규칙 R1)

| 파일 | 하는 일 |
|---|---|
| `bagio.py` | bag(mcap)에서 `/odom /cmd_vel /lf/pose /lf/path /imu /lf/map`을 pickle로 뽑는다. 이미지는 뺀다 |
| `gt_path.py` | 정답 경로: bag 자신의 `/lf/map` 선 → 골격 → 주행 경로를 따라 구간별 Dijkstra → 1 cm 폴리라인(odom 좌표) |
| `ctrl_host.py` | 패키지의 진짜 `ControlLoop` + `RuleController` + `WheelLimitedPublisher`를 ROS 없이 돌린다. yaml overlay는 launch 순서대로 적용한다 |
| `replay.py` | open-loop 재생: bag의 경로와 자세를 넣어 `/cmd_vel`과 비교한다. P6_04는 99.3 %가 1 cm/s 이내, 상관 1.000 (`a_lat` 0.05 확정) |
| `sim.py` | 폐루프 랩 시뮬 (아래 모델) |
| `validate.py` | 시뮬 기준 설정과 실제 랩을 트랙 위치별로 비교한다 |
| `batch.py`, `sweep.py`, `evaluate.py` | 병렬 실행, 스윕, 최종 짝 비교(Fisher p) |
| `report.py` | HTML 보고서(인라인 SVG)와 코너 확대 PNG |
| `gui.py` | tkinter 튜너: 프리셋/파라미터 → 시뮬 → 기준과 비교 그래프·표 → overlay yaml 저장 |
| `test_corner_tools.py` | 합성 L 트랙 테스트 (bag 불필요) |

시뮬 모델:

- **플랜트:** 바퀴 단위로 명령 지연 0.08 s, 1차 지연 0.04 s, 바퀴 가속 한계 1.2 m/s², 포화 0.265 m/s, 이득 0.955를 넣었다.
  - 이득은 P6_04에서 잰 값이다: odom 거리 / 명령 적분 = 0.955, 직진 0.246/0.26.
- **경로:** `bag` 모드는 실제 판단 경로를 로봇의 트랙 위치(s)로 골라 쓴다. 둥근 코너, 잡음, open 끝, 종점 T가 실제 그대로다.
  - `gt` 모드는 정답선을 카메라 시야(0.35–1.1 m)와 경로 길이(0.95 m)로 자르고, 1 cm 잡음을 넣는다.
- **검증 (bag 모드, P6_04)**

  | 항목 | 시뮬 | 실제 |
  |---|---|---|
  | 랩 | 100.2 s | 102.5 s |
  | 차축 오차 평균 | 1.25 cm | 1.23 cm |
  | 1 m 구간 시간 상관 | 0.962 | — |

  - 첫 1 m 빼고는 구간마다 0.1–0.2 s 이내로 맞는다. 첫 1 m 차이는 실차의 출발 저속 구간이다.
- **한계:** 플랜트와 경로는 코너 0.06–0.08 m/s에서 검증했다. 코너가 더 빠르면 생길 수 있는 영상 흐림, 차체 흔들림, 지도 번짐은 모델에 없다. bag 모드 경로는 기준 랩에서 기록된 것이라, 코너를 다르게 도는 전략(① pivot)에는 다소 불리하고, `gt` 모드는 유리하다. 그래서 두 모드를 모두 보고한다.

## 다시 돌리기

```bash
source /opt/ros/jazzy/setup.bash && source ~/lf_run_1205/p6/install/setup.bash   # line_follower_interfaces
D=~/lf_ctrl_corner/data; mkdir -p $D                                              # git 밖 (R10)
python3 experiments/control/corner/bagio.py /media/a/외장/bag/P6_04 $D/P6_04.pkl
python3 experiments/control/corner/gt_path.py $D/P6_04.pkl $D/P6_04_gt.npz --png ~/lf_ctrl_corner/gt_P6_04.png
python3 experiments/control/corner/replay.py $D/P6_04.pkl                         # 재생 일치 확인
python3 experiments/control/corner/validate.py P6_04 --mode bag --out ~/lf_ctrl_corner/val.png
python3 experiments/control/corner/evaluate.py P6_04 --seeds 10 --out ~/lf_ctrl_corner/results/final   # 160회, Jetson 약 6분
python3 experiments/control/corner/report.py P6_04 ~/lf_ctrl_corner/results/final ~/lf_ctrl_corner/report
python3 experiments/control/corner/gui.py                                          # 창 (DISPLAY 필요)
python3 -m pytest -q experiments/control/corner/test_corner_tools.py
```
