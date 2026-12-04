# 2026-12-04 실물 bag 공유본 — 제어 담당용 (영상·큰 배열 제외)

- 2026-12-04에 TurtleBot3 Waffle Pi(Jetson Orin Nano)에서 녹화한 실물 주행 bag 14개다.
- **카메라 영상(`/camera/image_raw`)과 인지 마스크·지도 배열(`/lf/perception/frame`, `/lf/map`, `/lf/map/patch`)은 뺐다.** 명령(`/cmd_vel`, `/lf/cmd_vel_gated`), 주행 궤적(`/odom`, `/lf/pose`, `/lf/odom0`), IMU, 경로(`/lf/path`), 배터리·미션 기록은 그대로 있다.
- 그래서 **이 bag만으로 인지를 다시 돌릴 수는 없다.** 대신 제어가 명령과 실제 주행을 비교하고, IMU·자세·경로를 보는 데 쓴다.

## 폴더 구조

```text
data/real_bags_20261204/
  README.md
  fig_cmd_vs_odom.png
  0_old_code/<bag>/<bag>.mcap + metadata.yaml
  3_spin_test/<bag>/...
  4_v4_autonomous/<bag>/...
  5_v4_failed/<bag>/...
  sidecars/<bag>.sys.csv, .tegrastats.log, .notes.txt, .recorder.log,
           <bag>.run_metadata.json
```

- MCAP 청크는 zstd다. `metadata.yaml`은 rosbag2가 읽는 파일이다.
- 옆 부가 파일은 ROS 데이터가 아니고 참고용이다. CPU·디스크·메모리 기록과 녹화 로그다.

## bag 목록 (14개)

아래 길이는 이 공유본 MCAP 기준이다. 시각은 한국 시간(KST)이다.
"판단·속도 설정"에서 12-04 자율 주행은 `competition.yaml`이 빠진 채 돌아 **planner=rule, 명령 최고 0.12 m/s**였다. (V4 bag은 `config/real_board_a.yaml`을 썼다.)

| 분류 | bag | 길이 s | 무엇을 한 주행인가 | 판단·속도 설정 |
|---|---|---:|---|---|
| 0_old_code | `20261204T091104_b9fddc88` | 175.0 | GCS 녹화 수정 뒤 첫 주행. 뒤에 설명하는 `/odom` 원점·점프 문제가 있다. | 구 코드(V10 기본). `run_metadata`에 `competition.yaml` 경로 기록 |
| 0_old_code | `20261204T091531_61cbb0d3` | 33.5 | 코너를 약 35 cm 일찍 꺾는지 분석하던 주행 | 구 코드(V10 기본) |
| 0_old_code | `20261204T102336_f3d4fa4d` | 44.3 | GCS 미션 시작(미션 게이트) 1·2회차 | 구 코드(V10 기본) |
| 0_old_code | `20261204T102634_50bb7129` | 45.3 | GCS 미션 주행. `/cmd_vel`이 72개뿐이다. | 구 코드(V10 기본) |
| 4_v4_autonomous | `v4_20261204T221725` | 264.1 | V4 첫 자율주행. START 22:17:58, KILL 22:20:24, 146 s 동안 12.1 m | V4, rule planner, 최고 0.12 m/s |
| 4_v4_autonomous | `fwd_v4_20261204T222546` | 318.4 | V4 정방향. START 22:27:22, KILL 22:29:03. 첫 코너에서 웨이브 쪽으로 직진한 문제 사례 | V4, rule planner, 최고 0.12 m/s |
| 4_v4_autonomous | `rev_v4_20261204T224028` | 239.6 | V4 역방향. START 22:42:04, KILL 22:43:22. 실행 직후 OpenCR이 스스로 움직여 기울기를 못 재고 기본값 0.33 deg를 씀 | V4, rule planner, 최고 0.12 m/s |
| 4_v4_autonomous | `fwd_v4_20261204T230704` | 65.2 | `odom_zero.py`로 원점을 보정한 뒤 정상 주행. START 23:07:11, KILL 23:08:11. `/lf/odom0` 포함 | V4, rule planner, 최고 0.12 m/s |
| 5_v4_failed | `fwd_v4_20261204T225745` | 38.6 | **실패 기록.** START 중단: 토크를 켜자 명령 없이 0.37 m/s로 혼자 직진 | V4, rule planner, 최고 0.12 m/s |
| 5_v4_failed | `fwd_v4_20261204T225914` | 242.7 | **실패 기록.** START 22:59:22. OpenCR이 혼자 0.26–0.44 m/s로 직진했고 0 명령에도 안 멈춤 | V4, rule planner, 최고 0.12 m/s |
| 5_v4_failed | `fwd_v4_20261204T230356` | 119.8 | **실패 기록.** START 23:04:26. `/odom`이 (13, 7) m대에서 시작해 지도(±6 m) 밖이라 제자리 회전. KILL 23:05:16 | V4, rule planner, 최고 0.12 m/s |
| 5_v4_failed | `rev_v4_20261204T225510` | 104.3 | **실패 기록.** START 중단: 모터 토크를 켜자 명령 없이 바퀴가 움직임 | V4, rule planner, 최고 0.12 m/s |
| 3_spin_test | `spin_ccw_20261204T213552` | 103.2 | 십자 위 제자리 3바퀴, 반시계, 느리게(평균 24 deg/s). odom=IMU +1081.95 deg | 제자리 회전 시험. 이 bag에는 `/cmd_vel`이 없다 |
| 3_spin_test | `spin_cw_20261204T213808` | 25.4 | 십자 위 제자리 3바퀴, 시계, 빠르게(평균 83, 최대 141 deg/s). odom=IMU −1080.15 deg | 제자리 회전 시험. 이 bag에는 `/cmd_vel`이 없다 |

## 토픽

bag마다 들어 있는 토픽이 조금씩 다르다. **원본에 있던 작은 토픽은 모두 남겼고**, 위에 적은 4개만 뺐다.

| 토픽 | 타입 | 대략 주기 | 무엇인가 |
|---|---|---:|---|
| `/imu` | `sensor_msgs/msg/Imu` | 약 20 Hz | 자이로·가속도. 기울기와 회전 확인 |
| `/odom` | `nav_msgs/msg/Odometry` | 약 20 Hz | 바퀴 오도메트리 위치·속도. 원점 문제는 아래 주의 사항 참고 |
| `/lf/odom0` | `nav_msgs/msg/Odometry` | 약 20 Hz | `odom_zero.py`로 원점을 보정한 odom. `fwd_v4_20261204T230704`에만 있다 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 약 50 Hz (구간에 따라 20–50 Hz) | 제어가 내보낸 명령(선속도·각속도) |
| `/lf/cmd_vel_gated` | `geometry_msgs/msg/Twist` | 약 50 Hz | 미션 게이트를 지난 뒤 실제로 베이스로 가는 명령. V4 bag에 있다 |
| `/lf/pose` | `line_follower_interfaces/msg/LfPose` | 약 20 Hz | odom 기준 자세, 누적 주행 거리, IMU 피치·고도 |
| `/lf/path` | `line_follower_interfaces/msg/LinePath` | 약 30 Hz | 판단이 만든 지역 경로(점 목록, 종점 상태) |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | 약 20 Hz | 배터리 전압·전류·잔량 |
| `/mission/state` | `line_follower_interfaces/msg/MissionState` | 약 3 Hz | 미션 상태, 주행 가능 여부, `run_id` |
| `/mission/gcs_snapshot` | `line_follower_interfaces/msg/GcsSnapshot` | 약 3 Hz | GCS용 미션·경로·안전 상태 묶음 |
| `/gcs/recording_status` | `line_follower_interfaces/msg/RecordingStatus` | 약 5 Hz | 녹화 상태. `bag_path`는 bag 이름만 남기게 고쳤다 |
| `/gcs/command_events` | `line_follower_interfaces/msg/GcsCommandEvent` | 이벤트 | GCS 명령 기록 |
| `/joy` | `sensor_msgs/msg/Joy` | — | 이 14개 bag에는 없다 |

- `line_follower_interfaces` 메시지는 이 저장소의 `src/line_follower_interfaces` 패키지를 빌드해야 `ros2 bag info/play`에서 타입이 읽힌다.
- 스키마 없이 raw 바이트만 읽으려면 `rosbags`로 3줄이면 된다.

```python
from rosbags.rosbag2 import Reader
with Reader('data/real_bags_20261204/4_v4_autonomous/fwd_v4_20261204T222546') as r:
    for conn, t, raw in r.messages(): print(conn.topic, t, len(raw))
```

## 여는 법

```bash
ros2 bag info data/real_bags_20261204/4_v4_autonomous/fwd_v4_20261204T222546
ros2 bag play data/real_bags_20261204/4_v4_autonomous/fwd_v4_20261204T222546 --clock
```

- `use_sim_time`을 켜려면 `--clock`과 노드 파라미터를 맞춘다.
- 제어만 볼 때는 `/lf/path`와 `/odom`을 `control_node`에 넣으면 된다. 카메라가 없으므로 `perception_node`는 돌릴 수 없다.
- Python으로 직접 읽는 예시는 위 3줄과 같다. `line_follower_interfaces` 타입을 풀려면 typestore에 메시지 정의를 등록해야 한다.

## 주의 사항

### (a) OpenCR이 명령 없이 움직인 사례

`/cmd_vel`이 0인데 `/odom` 속도가 0이 아닌 구간을 bag에서 직접 확인했다. (bag 시작을 0 s로 둔 시각)

| bag | 확인한 구간 | `/odom` 선속도 | 비고 |
|---|---|---:|---|
| `fwd_v4_20261204T225745` | 3.9–6.3 s (KST 22:57:50–22:57:52) | 0.103–0.369 m/s | `/cmd_vel`은 전부 0 |
| `fwd_v4_20261204T225914` | 4.2–193.1 s (KST 22:59:19–23:02:28) | 0.121–0.418 m/s | `/cmd_vel` 0인 샘플 1,358개 |
| `rev_v4_20261204T225510` | 19.8–55.1 s (KST 22:55:31–22:56:06) | −0.206–0.236 m/s | `/cmd_vel`은 전부 0 |
| `rev_v4_20261204T224028` | 173.3–237.6 s (KST 22:43:22–22:44:27) | −0.160–0.184 m/s | KILL 직전까지 명령 0 구간이 있음 |

원인은 확정하지 못했다. 조종기 입력이 원인으로 의심되지만 미확인이다.

### (b) `/odom` 원점·점프 문제 사례

| bag | 확인한 내용 |
|---|---|
| `20261204T091104_b9fddc88` | `/odom` 첫 위치가 **(−3477.51, 7822.17) m**였다. 10.25 s에 (−11234.81, 7987.50) m로 7,759 m 점프하고, 68.60 s에 (0, 0)으로 13,785 m 점프한다. 주행 시작 위치가 0이 아니다 |
| `fwd_v4_20261204T230356` | `/odom` 첫 위치가 **(12.68, 7.30) m**다. 지도가 ±6 m라 지도 0점 밖이 되어 제자리 회전했다 |
| `fwd_v4_20261204T230704` | `/odom` 첫 위치는 (12.69, 7.27) m지만, `/lf/odom0` 첫 위치는 **(−0.25, −0.06) m**다. `odom_zero.py` 보정 전후를 같이 볼 수 있다 |
| `v4_20261204T221725` | 안내받은 "198 s 부근 0.9 m 점프"는 **이 bag에서 확인하지 못했다.** 대신 `/odom` 위치 최대 계단은 0.061 m(95.9 s, 0.5 s 끊김 구간), 끊김을 뺀 정상 구간에서는 0.040 m(87.2 s), `/lf/pose`는 0.102 m(59.2 s)였고, 87.2 s에 `/odom` 선속도가 1.87 m/s로 튀었다. SD 카드 쓰기 포화로 0.5 s 센서 끊김은 원본 BAGS_INDEX에 17회로 적혀 있으나, 이 공유본의 `/odom`·`/imu`에서는 0.5 s 이상 끊김이 11회 보였다(17회는 확인 못 함) |

### (c) `5_v4_failed`는 실패 기록이다

`5_v4_failed/`의 4개 bag은 정상 주행 데이터가 아니다. OpenCR 자체 움직임, odom 원점 문제로 중단하거나 KILL한 기록이다. 제어 비교에 쓸 때는 "실패 사례"로만 쓰고, 정상 주행 통계에 섞지 않는다.

### (d) `rev_v4_20261204T223206`을 뺀 이유

이 bag은 이전 실행 노드가 꺼지지 않은 채 겹쳐 돌아 **노드가 두 벌**이었고 새 카메라 열기에 실패했다. 분석에 쓰면 안 되므로 공유본에서 뺐다.

## 뺀 bag (15개, 목록과 이유)

| 분류 | bag | 뺀 이유 |
|---|---|---|
| 1_teleop | `cam_20261204T182612`, `fwd_20261204T204355`, `fwd_20261204T205801`, `rec_20261204T210342`, `rev_20261204T211239`, `rev_20261204T212021`, `rev_20261204T212958`, `rev_20261204T214454`, `teleop_20261204T192753` (9개) | 조종기(OpenCR 직결) 주행이라 `/cmd_vel`이 없다. 제어 담당이 쓸 명령 기록이 없다 |
| 2_sensor_measure | `rec_20261204T200006`, `rec_20261204T200207`, `rec_20261204T200603`, `rec_20261204T203941` (4개) | 카메라·IMU·odom 측정 세션이다. 제어 주행 기록이 아니다 |
| 4_v4_autonomous | `v4a_20261204T220558` | 다른 세션의 V4 인지 보기 중 녹화라 내용을 확인하지 못했다 |
| 5_v4_failed | `rev_v4_20261204T223206` | 노드가 두 벌 겹쳐 돌아 분석에 쓸 수 없다 |

## 제어 담당에게 더 필요할 만한 것 (제안)

- 주행별 요약 표: 평균·최고 선속도, 각속도 범위, 명령 대 실제 속도 지연(ms), `/cmd_vel` 0인데 움직인 시간 비율.
- `fwd_v4_20261204T230704`처럼 `/odom`과 `/lf/odom0`가 같이 있는 bag에서 원점 보정 전후 비교.
- 같은 트랙의 정상 주행과 실패 주행을 짝지은 명령·속도 시계열 그림.

## 한계

- 카메라 영상과 인지 마스크·지도 배열이 없어서 인지·지도 재생은 이 공유본만으로 할 수 없다.
- 원본 영상과 외장하드 사본은 넣지 않았다.
- 검증 수치는 스크립트를 1회 돌린 값이다(미확인). 자세한 표는 `experiments/real_bags_share/RESULT_S2.md`에 있다.
- 개인 정보 점검은 문자열 패턴 검색이다. 패턴에 걸리지 않는 정보가 없다는 증명은 아니다.
