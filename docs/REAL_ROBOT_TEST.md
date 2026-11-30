# 실물 로봇 테스트 체크리스트

2026-11-26 · TurtleBot3 Waffle Pi / Jetson Orin Nano

목적은 두 가지다. 하나는 시뮬레이션과 같은 조건에서 주행 데이터를 남기는 것, 다른 하나는 정지·직진 기록으로 IMU·엔코더·카메라의 실제 잡음 크기를 재는 것이다. 결과는 `experiments/real/analyze_static.py`로 분석한다. 이 문서는 그대로 따라 할 수 있는 순서만 담는다.

관련 파일:

| 파일 | 역할 |
|---|---|
| `src/line_follower/line_follower/vision.py` | 카메라 모델 (640×480, HFOV 1.085595 rad, 축에서 0.076 m 앞, 지면에서 0.103 m 위) |
| `src/line_follower/config/rule.yaml` | 시뮬레이션 설정. `use_sim_time: true`이므로 실물에서 그대로 쓰지 않는다 |
| `src/line_follower/launch/robot.launch.py` | 실물용 launch: `ros2 launch line_follower robot.launch.py` (카메라 + 베이스 + 20초 뒤 follower, `use_sim_time:=false`) |
| `experiments/real/record_run.sh` | rosbag + 메타데이터 YAML 기록 |
| `experiments/real/analyze_static.py` | 정지·직진 bag 분석 |

---

## 0. 준비물

- 줄자(3 m 이상), 마스킹 테이프, 직각자 또는 삼각자
- **체커보드**: 내부 코너 9×6, 칸 25 mm, 단단한 판(폼보드)에 평평하게 붙여 인쇄하고 칸 크기를 자로 확인한다(렌즈 내부 보정이 없으면 정밀도 0.994 → 0.946, `distortion_offline.py`). 명령: `python3 experiments/jetson/calibrate_camera.py intrinsics --images <사진 폴더> --board 9x6 --square 0.025 --out calib.yaml`(사진 15–25장, 화면 구석까지 기울여 가며), 이어서 `mount`(`REAL_ROBOT_SETUP.md` 6번)
- 로봇 배터리(충전 완료), 예비 배터리, 전압계
- 노트북(ROS 2 Jazzy, 같은 `ROS_DOMAIN_ID`), 카메라/조명 사진용 휴대폰
- 정지 수단(비상정지 버튼 또는 텔레옵 조종기, 그리고 아래의 `/cmd_vel` 0 명령)
- 인쇄한 이 체크리스트와 `run_log.md`

---

## 1. 시작 전

### 1.1 코드와 실행 환경

- [ ] 로봇과 노트북의 `ROS_DOMAIN_ID`가 같다.
- [ ] `ros2 topic list`에 `/camera/image_raw`, `/odom`, `/imu`, `/cmd_vel`이 보인다.
- [ ] `ros2 topic hz /camera/image_raw`가 약 30 Hz, `/imu`가 100 Hz 이상, `/odom`이 20 Hz 이상인지 확인한다. 실제 `/imu` 주기를 여기 적는다(`turtlebot3_node`는 20 Hz일 수 있음 — 인지 IMU 필터·속도 적분은 2026-11-28부터 시간 기반이라 20–200 Hz 모두 동작, 시험 `test_imu_filters_and_speed_do_not_depend_on_the_imu_rate`).
- [ ] `ros2 topic echo /camera/image_raw --field width --once`가 640, `height`가 480인지 확인한다.
- [ ] 실물에서는 `robot.launch.py`를 쓴다. `config/rule.yaml`은 시뮬레이션용(`use_sim_time: true`, 트랙별 `speed_profile`)이므로 그대로 load하지 않는다.
- [ ] 첫 주행은 `v_max`를 0.10–0.15 m/s로 낮춘다. `ros2 param set /follower_node v_max 0.12`처럼 실행 중에 바꾸거나, 실물용 YAML 사본을 만들어 `speed_profile: [0.0]`로 둔다.
- [ ] 기록 스크립트는 ROS 2가 source된 셸에서 실행한다. 컨테이너와 호스트가 같은 네트워크/도메인이면 어느 쪽에서 실행해도 된다.

### 1.2 카메라 장착 확인

먼저 로봇을 평평한 바닥에 두고 모터를 끈다. 축(바퀴 축) 위치를 바닥에 표시하고, 렌즈 중심까지의 값을 잰다.

- [ ] 높이: 바닥에서 렌즈 중심까지 **0.103 m** (허용 ±0.005 m). 다르면 실제 값을 적어 두고 리드에게 알린다. `vision.py`의 `CAM_H`를 임의로 고치지 않는다.
- [ ] 전후 위치: 축에서 렌즈 중심까지 **0.076 m 앞**. 줄자를 축 표시에서 렌즈 중심까지 수평으로 잰다.
- [ ] 좌우 수평(roll): 카메라가 기울지 않았는지 눈으로 확인한다. 아래 테이프 방법에서 선이 좌우로 기울면 roll이 있다.
- [ ] 렌즈/브래킷 나사가 풀리지 않았는지, 케이블이 렌즈를 당기지 않는지 확인한다.

#### 테이프로 피치 재기

`vision.py`는 카메라 광축이 지면과 수평인 모델(θ=0)이다. 노드의 `REST_PITCH`는 0.33°(앞이 살짝 들린 상태)를 가정한다. 두 값의 차이는 0.6 m에서 약 3 px이므로, 어느 쪽에 맞출지 정해 두고 기록한다. 실물 기본값은 `REST_PITCH`에 맞추는 것을 권한다.

1. 축 위치에서 앞으로 0.4, 0.6, 0.8, 1.0 m 지점에 바닥과 수직인 테이프 선을 붙인다. 선은 로봇 진행축과 직각이어야 한다(양쪽 같은 거리 확인).
2. 로봇을 축 표시 위에 두고, 진행 방향은 테이프와 수직으로 맞춘다. 로봇은 움직이지 않는다.
3. `rqt_image_view`로 `/camera/image_raw`를 열고 한 장을 저장한다. 파일 이름은 `cam_check_<날짜>.png`.
4. 그림에서 각 테이프 선의 **행(row, 위가 0)** 을 읽는다. 이미지 뷰어가 좌표를 보여 주지 않으면, 예상 행 근처만 잘라 픽셀 좌표를 읽어도 된다.
5. 아래 표와 비교한다. 행이 표보다 크면 카메라가 위로 들린 것(+), 작으면 아래로 숙인 것이다. **5 px ≈ 0.5°**, 약 **10 px ≈ 1°**다.

| 축에서 거리 x | θ=0° 예상 행 | θ=0.33° 예상 행 |
|---:|---:|---:|
| 0.4 m | 408 | 412 |
| 0.6 m | 344 | 347 |
| 0.8 m | 315 | 318 |
| 1.0 m | 299 | 302 |

정확한 피치는 다음 식으로 구한다. `v`는 읽은 행, `CY=239.5`, `FX=530.47`, `CAM_H=0.103`, `xc = x - 0.076`이다.

```text
tau = (v - CY) / FX
theta = atan2(tau*xc - CAM_H, tau*CAM_H + xc)   # rad, +면 위로 들림
```

- [ ] 0.6 m에서 읽은 행이 목표(0° 또는 0.33°)에서 ±5 px 안쪽이다.
- [ ] 1.0 m에서도 같은 방향으로 ±10 px 안쪽이다. 거리에 따라 오차가 커지면 높이(`CAM_H`)가 모델과 다른 것이다.
- [ ] 테이프 선이 좌우로 기울지 않는다. 왼쪽과 오른쪽 끝의 행 차이가 3 px를 넘으면 roll을 의심하고 브래킷을 다시 맞춘다.
- [ ] 높이나 피치가 허용 범위를 벗어나면 억지로 구부리지 말고, 실제 값을 `run_log.md`와 메타데이터 `notes`에 적는다.

### 1.3 노출과 화이트밸런스

기본 선 검출(V7, `rule.method: blackhat`)은 주변 바닥보다 30 이상·25 % 이상 어두운 칸을 선으로 본다(국소 대비). 전체 밝기 변화에는 강하지만, 포화(하얗게 날아감)로 대비가 사라지거나 심한 플리커가 있으면 약하다.

- [ ] 우리 카메라는 CSI(IMX219, Argus)라서 `v4l2-ctl` 노출 제어가 없다. 노출·이득·화이트밸런스는 `csi_camera` 노드 파라미터로 고정한다(GStreamer `nvarguscamerasrc` 속성).
  - 노출 고정: `-p exposure_ns:=<나노초>` (0 = 자동), 이득 고정: `-p gain:=<1–16>` (0 = 자동), 자동 노출 잠금: `-p aelock:=true`
  - 화이트밸런스: `-p wbmode:=<0 끔, 1 자동, 2 백열등, 3 형광등, 5 주광 ...>`
  - 정한 값을 실행 기록에 적는다(시작 로그에 파이프라인 문자열이 찍힌다).
- [ ] 노출 시간은 **8.33 ms**(`-p exposure_ns:=8333333`)로 고정한다(2026-11-29 정리, 예전 "4 ms 이하" 지침 대체). 한국 전원 60 Hz → 조명이 120 Hz로 깜빡이고, 롤링 셔터라 짧은 노출에서는 화면에 가로 띠가 생긴다. 오프라인 시험(`experiments/eval/exposure_offline.py`, Isaac 검증 프레임 160장, 블랙햇): 깜빡임이 깊은 조명(LED, 변조 100 %)에서 정밀도 2 ms 0.973, 4 ms 0.988, 8.33 ms 0.994(깜빡임 없음과 같음). 번짐은 회전 1.5 rad/s·16.7 ms(13 px)에서도 정밀도·재현율이 그대로였다. 실내가 너무 어두워 8.33 ms로도 부족하면 16.67 ms(배수)로, 이득은 그 다음에 올린다. 어두우면 노출 대신 이득(`gain`)을 올린다.
  - 같은 자리에서 **초점**도 본다: 2 cm 검은 테이프를 진행 방향에 가로로 1.2 m 앞에 붙이고 영상에서 테이프 행이 매트보다 얼마나 어두운지 잰다: (매트 밝기 − 테이프 행 밝기) / 매트 밝기가 0.25(블랙햇 문턱 `rule.bh_rel`)를 넘어야 검출된다. 흐리면 렌즈를 돌려 1 m 근처에 초점을 맞춘다 — 먼 시야 재현율이 번짐 0.3 px 0.96, 0.7 px 0.61, 1.5 px 0.33으로 초점에 가장 민감하다(`docs/VERSIONS.md` "먼 시야 재현율을 올리는 방법").
- [ ] 같은 세션에서는 노출과 화이트밸런스를 **고정**한다. 자동 노출/자동 WB가 계속 바뀌면 run끼리 비교할 수 없다.
- [ ] 매트가 하얗게 포화되지 않았는지, 선이 충분히 어두운지 확인한다. 대략 매트 90–200, 선 60 이하를 목표로 한다.
- [ ] 해외(50 Hz) 조명이면 10 ms 배수로 바꾼다. 영상에 가로 띠가 보이면 노출이 배수에서 벗어난 것이다.
- [ ] 조명이 바뀌면(햇빛 방향, 형광등 교체 등) 다시 고정하고 그 사실을 적는다.

### 1.4 조명 사진

- [ ] 로봇 높이에서 진행 방향, 좌우, 위쪽(천장)을 찍는다. 시작점·중간·먼 쪽에서 각각 찍는다.
- [ ] 창문, 직사광, 그림자 띠, 바닥 반사, 조명 종류(형광등/LED/백열)를 메모한다.
- [ ] **타일 이음매**: 22 cm 타일 사이 틈이 보이는지 로봇 카메라 높이(10 cm)에서 0.3·0.6·1 m 앞을 찍고, 틈 폭(mm)과 매트보다 얼마나 어두운지 적는다. 2 mm 넘게 어둡게 보이면 `rule.thin_open: 3`(`experiments/isaac/params/thin_open3.yaml`과 같은 키)을 켠다 — 오프라인 시험에서 2 mm·어두움 0.6 이음매가 V8 정밀도를 0.994 → 0.726으로 떨어뜨리고, 켜면 0.994로 돌아온다(`docs/VERSIONS.md` "타일 이음매"). 이음매가 안 보이면 켜지 않는다(최종 지도 재현율 −0.007).
- [ ] 파일은 `lighting/<날짜>_<장소>_<방향>.jpg`로 저장한다.
- [ ] run 도중 조명이 바뀌면 사진을 다시 찍고 `run_log.md`에 시각을 적는다.

### 1.5 시작 위치 T와 스폰

- [ ] 로봇의 바퀴 축을 출발/도착선 T 위에 정확히 둔다. 로봇 중심이 선의 가운데에 오게 한다.
- [ ] 진행 방향은 선이 이어지는 쪽으로 맞춘다. 선이 카메라 앞 0.31–0.62 m 구간에 보여야 한다.
- [ ] 주행 경로 앞 0.5 m 안에 손, 케이블, 물체가 없다.
- [ ] `finish_min_dist`를 확인한다. 코드 기본값은 10 m, `rule.yaml`은 14 m다. 한 바퀴 트랙 길이보다 작아야 T에서 멈춘다. 실물 설정에 이 값을 적는다.
- [ ] `ros2 topic echo /odom --once`와 `ros2 topic echo /imu --once`가 들어오는지, `/cmd_vel`이 0인지 확인한 뒤 시작한다.

### 1.6 배터리와 안전

- [ ] 배터리를 만충한다. 전압과 충전 상태를 적는다.
- [ ] 저전압이면 속도와 엔코더 값이 달라지므로 주행을 중단한다.
- [ ] 비상정지 버튼 또는 텔레옵 정지 버튼을 손 닿는 곳에 둔다.
- [ ] 로봇을 정지시키는 명령을 미리 익힌다:
  ```bash
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
  ```
- [ ] 첫 동작은 바퀴를 블록 위에 올린 채로 `/cmd_vel`과 바퀴 방향을 확인한다.
- [ ] 첫 주행은 낮은 속도로 한다. 사람이 로봇 옆에서 언제든 정지할 수 있게 한다.
- [ ] 로봇이 선을 벗어나거나, 센서 rate가 떨어지거나, 이상한 소리가 나면 즉시 멈추고 원인을 적는다.

---

## 2. 주행 중

모든 run의 공통 순서:

1. `record_run.sh`를 먼저 실행하고 1–2초 기다린다.
2. 로봇을 움직인다. 끝나면 1–2초 더 세워 둔 뒤 기록을 멈춘다.
3. `ros2 topic hz`로 카메라·IMU·odom rate를 확인한다. 카메라가 20 Hz 아래로 떨어지거나 큰 gap이 보이면 그 run은 버린다.
4. 실제 이동 거리, 속도, 결과, 특이사항을 `run_log.md`에 적는다.

기록 명령 예:

```bash
cd ~/26_robotprogramming_project
OUT_DIR=$PWD/bags/real/20261126_tb3 \
  ./experiments/real/record_run.sh static_30s --notes "정지, 모터 off, 30초"
```

스크립트는 `/camera/image_raw`가 없고 `/camera/image_raw/compressed`가 있으면 압축 토픽을 기록한다. 단, follower는 raw 토픽을 구독하므로 follower 주행에서는 raw가 반드시 있어야 한다.

bag에는 카메라(raw 또는 compressed), `/camera/camera_info`, `/odom`, `/imu`, `/cmd_vel`, `/tf`, `/tf_static`, `/line_follower/debug`가 들어간다. 실행 중에 없는 토픽은 건너뛴다.

### 2.1 정지 30초 (IMU·odom·카메라 기준)

- [ ] follower를 끄거나 `v_max`를 0으로 둔다.
- [ ] 로봇을 평평한 바닥에 두고 30초 동안 건드리지 않는다.
- [ ] 기록 이름: `static_30s`
- [ ] 같은 조건에서 2–3회 반복한다(온도 드리프트 확인용).
- [ ] 사람이 테이블을 두드리거나 케이블을 건드리지 않는다.

### 2.2 직진 2 m, 3가지 속도

- [ ] follower를 끄고 텔레옵 또는 `/cmd_vel` 직접 발행으로 움직인다.
- [ ] 바닥에 2 m 구간을 테이프로 표시한다.
- [ ] 속도: **0.06, 0.12, 0.20 m/s** (로봇이 못 내면 0.08, 0.15, 0.22). `v_max`보다 낮게.
- [ ] 각 속도에서 2 m를 직진하고, 끝에서 반드시 0 명령을 보낸다.
- [ ] 기록 이름: `straight_v006_01`, `straight_v012_01`, `straight_v020_01` (각 2회면 `_02`).
- [ ] 실제로 간 거리와 걸린 시간을 적는다. 출발 시점과 2 m 도착 시점의 자세도 가능하면 적는다.

직접 발행 예(끝나면 Ctrl-C 후 0 명령):

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.12}, angular: {z: 0.0}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

### 2.3 제자리 회전 (좌/우)

- [ ] follower를 끈다.
- [ ] 바닥에 시작 방향과 90° 지점을 표시한다.
- [ ] `angular.z = +0.5 rad/s`(좌회전), `-0.5 rad/s`(우회전)로 돌린다.
- [ ] 90°는 약 3.14초, 360°는 약 12.57초 동안 명령한다.
- [ ] 기록 이름: `turn_left_90_01`, `turn_right_90_01`, `turn_left_360_01`.
- [ ] 실제로 돈 각도(바닥 표시로 확인)와 걸린 시간을 적는다. 바퀴 미끄러짐을 보기 위한 자료다.

### 2.4 follower로 한 바퀴

- [ ] `robot.launch.py`로 follower를 켠다. `use_sim_time:=false`인지 확인한다.
- [ ] `v_max`는 낮게(0.10–0.15) 시작한다. 첫 랩은 속도보다 완주가 목적이다.
- [ ] 시작 T에 로봇을 두고 기록을 먼저 시작한 뒤 follower를 켠다.
- [ ] 기록 이름: `lap_follower_01`, `lap_follower_02`.
- [ ] T에서 멈추면 한 바퀴 완료다. 멈추지 않거나 이탈하면 즉시 정지하고, 이탈 지점과 이유를 적는다.
- [ ] 가능하면 2–3바퀴 반복한다. 같은 설정을 유지하고, 설정을 바꾸면 새 run 이름을 쓴다.
- [ ] `ros2 param dump /follower_node > lap_follower_01_params.yaml`로 당시 파라미터를 남긴다.

---

## 3. 끝난 뒤

### 3.1 bag 확인과 정리

- [ ] 각 run의 `ros2 bag info <bag>` 출력을 `bag_info_<run>.txt`로 저장한다.
- [ ] bag 폴더 옆에 `record_run.sh`가 만든 `<run>.yaml`이 있는지 확인한다.
- [ ] 메타데이터에 날짜, 로봇 이름, 배터리, 노트, git commit이 들어 있는지 확인한다.
- [ ] 실패한 run도 지우지 말고 `failed` 표시를 해서 남긴다.

### 3.2 파일 이름과 폴더 구조

```text
bags/real/20261126_tb3/
  20261126_140000_static_30s/
  20261126_140000_static_30s.yaml
  20261126_141000_straight_v006_01/
  20261126_141000_straight_v006_01.yaml
  20261126_141200_straight_v012_01/
  20261126_141200_straight_v012_01.yaml
  20261126_141400_straight_v020_01/
  20261126_141400_straight_v020_01.yaml
  20261126_142000_turn_left_90_01/
  20261126_142000_turn_left_90_01.yaml
  20261126_142100_turn_right_90_01/
  20261126_142100_turn_right_90_01.yaml
  20261126_143000_lap_follower_01/
  20261126_143000_lap_follower_01.yaml
  lap_follower_01_params.yaml
  cam_check_20261126.png
  cam_controls_20261126.txt
  lighting/
  run_log.md
  bag_info_static_30s.txt
  ...
```

`run_log.md`에는 최소한 아래 표를 남긴다.

| run | 시각 | 속도/명령 | 실제 거리/각도 | 결과 | 특이사항 |
|---|---|---|---|---|---|
| static_30s | 14:00 | 0 | – | 성공 | 배터리 11.9 V |
| straight_v006_01 | 14:10 | 0.06 m/s | 2.00 m, 34 s | 성공 | – |
| turn_left_90_01 | 14:20 | +0.5 rad/s | 88° | 성공 | 살짝 미끄러짐 |
| lap_follower_01 | 14:30 | v_max 0.12 | 1바퀴 | 성공 | T에서 정지 |

### 3.3 분석

정지 bag과 직진 bag을 함께 넣는다.

```bash
python3 experiments/real/analyze_static.py \
  bags/real/20261126_tb3/20261126_140000_static_30s \
  bags/real/20261126_tb3/20261126_141000_straight_v006_01 \
  --out bags/real/20261126_tb3/real_analysis.json
```

`--help`로 옵션을 볼 수 있다. `numpy`가 필요하고, bag은 `rosbag2_py`가 있으면 그것으로, 없으면 python `mcap` 패키지나 `.db3` 파일로 읽는다.

출력에서 확인할 것:

- IMU 자이로/가속도 축별 bias와 noise std (`std_diff`는 움직임에 덜 민감한 추정값)
- 정지 시 odom 위치·yaw 드리프트, 직진 시 횡방향 편차와 yaw 변화
- 카메라 평균 rate, 프레임 간격 표준편차, 최대 gap
- IMU와 카메라의 시간 오프셋은 회전 bag과 영상 복호가 있어야 계산할 수 있다. 이 스크립트는 rate와 stamp jitter까지 보고하고, 오프셋은 `not_computed`로 남긴다.

### 3.4 데이터를 넘기는 방법

- [ ] bag, 메타데이터 YAML, 카메라 확인 이미지, 조명 사진, `run_log.md`, 분석 JSON을 한 폴더에 모은다.
- [ ] `build/`, `install/`, `log/`와 다른 사람의 bag은 넣지 않는다.
- [ ] 압축과 체크섬:
  ```bash
  tar -C bags/real -czf real_20261126_tb3.tar.gz 20261126_tb3
  sha256sum real_20261126_tb3.tar.gz > real_20261126_tb3.tar.gz.sha256
  ```
- [ ] 리드가 정한 위치에 올리고, 압축 파일과 체크섬을 함께 전달한다.
- [ ] 함께 알릴 것: 로봇 이름, 카메라 설정(노출/WB), 배터리 상태, run 개수와 실패 내역, 조명 변화, 카메라 장착 실측값(높이/피치/roll), `git commit`.
- [ ] 원본 bag은 지우지 않는다.

---

## 4. 이번에 확인하지 못한 것

`record_run.sh`와 `analyze_static.py`는 이 환경에서 ROS를 실행할 수 없어 `python3 -m py_compile`, 모의 `ros2` 명령, 모의 bag으로만 확인했다. 실제 ROS 2 Jazzy에서 `rosbag2_py`, mcap 플러그인, 카메라 토픽 이름, `/tf_static` QoS는 첫 실행 때 한 번 더 확인한다.

## 카메라 지연 측정 (첫날, 2026-11-27 추가)

노드는 영상 시각의 자세로 선을 지도에 찍는다. 시각이 33 ms만 틀려도 회전 중에 선이 어긋나 지도 정밀도가 크게 떨어진다(Isaac 로그 재현: 정밀도 0.934 → 0.735, `docs/PERCEPTION_HANDOFF.md` 7장). 실물 카메라 드라이버는 영상을 발행한 순간의 시각을 붙이므로, 노출과 전송만큼 늦다.

1. 로봇을 제자리에서 좌우로 회전시키며(0.5–1.5 rad/s) bag을 녹화한다: `/camera/image_raw`, `/imu`, `/odom`.
2. 바닥의 직선 하나를 보면서, 영상에서 잰 선 방향 변화와 IMU 적분 방향이 가장 잘 맞는 시차를 찾는다(상호상관). 이것이 `image_delay`다.
3. `config/robot.yaml`에 `image_delay: <값>`을 넣는다. `robot.yaml`은 자세 동기화(`pose_sync_imu: true`)가 켜져 있다(`docs/PERCEPTION_HANDOFF.md` 7장). `csi_camera`는 발행 순간 시각을 찍으므로, `image_delay`를 재기 전 첫 주행은 동기화를 끄는 오버레이 `experiments/isaac/params/real_day1_nosync.yaml`로 한다. 회전 중 지도가 겹쳐 그려지지 않는지 `/lf/map`으로 확인한다.

## 첫날 짝 비교 (2026-11-28 고침)

넓은 시야(앞 1.3 m)는 카메라가 낮아서(0.103 m) 자세 오차에 가장 약하다. 피치가 1° 틀리면 1.3 m 지점 거리 오차는 −21/+32 cm, 0.85 m 지점은 −9/+12 cm다. roll 1°이면 옆 0.8 m·앞 1.3 m 지점이 16–20 cm 어긋난다. 그래서 첫날은 아래 세 설정을 같은 장면·같은 노출로 짝지어 비교한다. 오버레이는 `extra_params:=`로 `robot.yaml` **위에 덧붙인다**(`params_file:=`은 `robot.yaml`을 통째로 바꿔, 일부 키만 든 파일을 주면 노드 기본값인 `threshold`·0.25 m/s로 조용히 돈다).

| 이름 | 무엇 | 실행 (저장소 루트에서) |
|---|---|---|
| 기준 V8 | `robot.yaml` 그대로(V8 기본값), 영상 지연을 재기 전이라 동기화 끔 | `ros2 launch line_follower robot.launch.py extra_params:=$PWD/experiments/isaac/params/real_day1_nosync.yaml` |
| 비교 V7 지도 규칙 | 위 + 지도 "최근 관측이 덮어씀" | `ros2 launch line_follower robot.launch.py extra_params:=$PWD/experiments/isaac/params/real_day1_nosync.yaml,$PWD/experiments/isaac/params/v7_map.yaml` |
| 좁은 시야 | 기준 V8 + 시야 앞 0.85 m, 좌우 ±0.55 m | `LF_X_FAR=0.85 LF_Y_HALF=0.55 ros2 launch line_follower robot.launch.py extra_params:=$PWD/experiments/isaac/params/real_day1_nosync.yaml` |

각 실행의 시작 로그 `settings:` 줄에서 `rule.method=blackhat`, `map_near_priority`(V8 True, V7 False), `pose_sync_imu=False`, `rest_pitch_auto=True`, `calib=<쓴 calib.yaml>`, `x_far`를 확인한다. `ros2 param get /follower_node v_max`는 0.12다(컨테이너에서 단일·4노드 모두 확인, 2026-11-28). 출발 전 20초 대기가 끝나면 `rest pitch … deg from N IMU samples` 줄이 나온다: 이 값이 Isaac의 0.33°와 0.3° 넘게 다르면 IMU 바이어스가 있다는 뜻이고, `rest_pitch_auto`가 그것을 흡수한다.

**한 줄 점검 (2026-11-29):** 카메라와 베이스만 띄우고(follower 없이, `ros2 launch line_follower robot.launch.py` 대신 카메라·베이스 노드만) 로봇을 건드리지 않은 채 `python3 experiments/jetson/day1_check.py`를 돌리면 20초 동안 카메라·IMU·odom 주기, 정지 피치 평균·표준편차(기록만, `lowpass` 유지)·노드가 쓸 정지 표본 수(≥ 200), 가속도 잔차, 정지 요 표류, 평균 밝기, 깜빡임 띠 세기(화면을 가로지르는 선은 빼고 맞춤)를 판정 줄로 출력한다. 출력을 이 문서 1.1에 붙인다.

**기동 순서와 정지 측정 (2026-11-28 밤 고침, 리뷰 P1·P8):**
1. launch **전에** 로봇을 출발점에 놓고, launch 뒤 20초 동안 아무도 로봇에 손대지 않는다. 대기 중 IMU 피치를 모두 정지 피치 표본으로 쓰므로, 만지면 정지 피치가 오염된다.
2. 20초 규칙(R3)은 launch가 지킨다(`start_after:=20.0`). 단일 노드는 `start_delay`(2 s)에 떠서 `start_hold_s = start_after − start_delay`(18 s) 동안 `/cmd_vel` 0을 낸다. 이 값은 launch가 yaml보다 뒤에 넣으므로 `params_file:=`로 바꿔도 사라지지 않는다. 4노드는 인지·지도 노드가 2 s, 판단·제어 노드가 20 s에 뜬다. 컨테이너 확인(2026-11-28): 4노드 판단 20.97 s·제어 21.03 s, 단일 `params_file:=rule.yaml`에서도 `start_hold_s` 18.0.
3. 출발 직후 로그 `rest pitch X deg, accelerometer residual Y m/s2 from N IMU samples`에서 확인한다: **N ≥ 200**(측정 18 s의 앞 20 %를 버리므로 0.8 × 18 s × IMU Hz — IMU 14 Hz 이상이면 통과, `day1_check.py`가 같은 식으로 미리 판정), **|Y| < 0.2 m/s²**(넘으면 대기 중 로봇이 움직였거나 IMU 이상). 같은 줄의 `std`(정지 중 IMU 피치 흔들림)는 기록만 한다: 정지 std는 주행 진동과 가감속 가짜 피치를 재지 못하므로 `camera_pitch_source`는 `lowpass`를 유지하고, `hybrid`는 2.2 직진 bag을 재생해 정속 구간 피치 std·자이로 y와 가감속 구간 최대 피치를 본 뒤에만 다시 본다(리뷰 11-29 09:00 P5). N이 50 아래면 경고가 나오고 기본 0.33°를 쓴다.

**자이로 배율 (2026-11-29):** 바닥에 테이프로 방향 표시를 하고 제자리에서 360°를 5번 돌린 뒤(`ros2 topic pub /cmd_vel`로 천천히), `/imu` 쿼터니언 요의 누적 변화와 실제 1800°를 비교한다. 오차가 2 %(36°)를 넘으면 인지 담당에게 알린다. 공식 트랙 폐루프 로그를 다시 적분한 시험에서 V8 재방문 이중 선은 +1 % 0.2 %, +2 % 0.7 %다(`docs/VERSIONS.md` "재방문 이중 선", 오후 정정 — 오전의 "+2 % 29.5 %"는 평가 도구 결함). 결과를 여기 적는다.

**렌즈 내부 보정은 필수 (2026-11-29):** 남은 왜곡 |k1| ≤ 0.02는 무해하지만, 보정 없이 k1 −0.1이면 선 정밀도 0.994 → 0.946이다(`docs/VERSIONS.md` "렌즈 왜곡 잔차"). 체커보드 보정의 k1·k2를 `calib.yaml`에 넣고 시작 로그 `settings:` 줄의 `dist=`가 `none`이 아닌지(그리고 `cam_h`, `fx`, `mount_roll`이 보정값인지) 확인한다.

**카메라 높이:** 높이 오차 5 mm만으로 지도 정밀도가 0.98 → 0.75(+5 mm), 1 cm면 0.59다. `selfcal`은 높이를 피치와 구별하지 못한다. `mount`가 잰 `cam_h`를 자로 한 번 더 확인하고(렌즈 중심–바닥), 받침이나 배터리 위치를 바꾸면 `mount`를 다시 한다.

**장착 보정(`mount`) 주의:** `calib.yaml`의 `pitch`는 몸체 기준이다. 보드 사진을 찍는 순간 `/imu` 피치를 읽어(`ros2 topic echo /imu --once`의 쿼터니언 → 피치) `--body-pitch-deg`로 넘긴다. `mount`가 roll이 0.3°를 넘는다고 경고하면 받침을 고치고 다시 잰다.

**피치 자동 보정 (짝 비교 전에 먼저):** 피치가 1° 틀리면 지도 정밀도가 0.41까지 떨어지고 Isaac 폐루프가 0/10이다(`docs/VERSIONS.md` "카메라 피치 오차 견딤 시험"). 코너가 몇 개 있는 코스를 천천히 8 m 이상 한 번 달리며 인지 로그를 남기고(`LF_PERCEPTION_LOG=<폴더>`), `python3 experiments/jetson/calibrate_camera.py selfcal --log <폴더> --calib <지금 calib.yaml> --out <새 calib.yaml>`로 피치와 roll을 고친다(번갈아 두 번 찾는다). 보정값이 0.1° 이하가 될 때까지 새 calib로 한 번 더 달려 확인한다. 언덕 구간 프레임은 자동으로 뺀다. 체커보드 장착 보정(`mount`)을 먼저 하고 `selfcal`로 확인·미세 조정한다. 피치가 틀려 선을 벗어나며 끝난 3.5 m 이상의 주행 로그로도 10/10회 0.08° 안으로 맞혔고, 그 보정으로 다시 달리면 Isaac에서 0/10 → 10/10 완주였다.

판정 (정지 상태, 바닥 테이프):
- 0.5 m·1.0 m 지점 테이프의 BEV 위치 오차가 2 cm 이하인지 본다. 1.0 m에서 2 cm를 넘고 0.5 m에서는 괜찮으면 피치·높이 보정(`calibrate_camera.py mount`)을 다시 하고, 그래도 넘으면 좁은 시야를 기본으로 쓴다.
- 제자리 회전 bag과 저속 주행 bag으로 지도를 다시 만들어 정밀도를 비교한다(`perception_log_tool.py rebuild`). 정밀도 0.95 이상인 설정 가운데 재현율이 가장 높은 것을 고른다.
- 결과는 `run_log.md`에 설정 이름과 함께 적는다.
