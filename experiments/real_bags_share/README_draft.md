# 2026-12-04 실물 bag 공유본 (영상 제외) — README 초안

이 문서는 `data/real_bags_20261204/`에 넣을 README의 초안이다. **아직 `data/` 폴더와 공유 bag은 만들지 않았다.**

## 무엇인가

- TurtleBot3 Waffle Pi(Jetson Orin Nano)에서 2026-12-04에 녹화한 ROS 2 bag 29개다.
- 원본은 카메라 영상(`/camera/image_raw`)을 포함해 MCAP 119.53 GB(111.32 GiB)였다.
- 이 공유본은 **카메라 영상 토픽만 뺀다.** IMU, odom, cmd_vel, pose, path, 인지·지도·판단 토픽은 남긴다.
- MCAP 청크는 zstd다. 영상 제외 zstd 추정 합계는 116.1 MB, 영상+큰 배열 제외는 29.6 MB다(추정, `experiments/real_bags_share/SIZE_TABLE.md`).
- **영상이 없으므로 영상에서 인지/지도를 다시 만드는 재현은 이 공유본만으로 할 수 없다.** 기록된 인지 프레임과 지도로 지도·판단·제어를 재생하는 용도다.

## 폴더 구조(제안)

```text
data/real_bags_20261204/
  README.md
  INDEX.csv
  0_old_code/<bag>/<bag>_0.mcap
  0_old_code/<bag>/metadata.yaml
  1_teleop/<bag>/...
  2_sensor_measure/<bag>/...
  3_spin_test/<bag>/...
  4_v4_autonomous/<bag>/...
  5_v4_failed/<bag>/...
  sidecars/<bag>.sys.csv
  sidecars/<bag>.tegrastats.log
  sidecars/<bag>.notes.txt
  sidecars/<bag>.recorder.log
```

- bag마다 MCAP과 `metadata.yaml`만 둔다. `run_metadata.json`은 개인 환경 문자열이 있어 공유 전에 정리하거나 뺀다.
- 옆 부가 파일은 `sidecars/`에 모은다. ROS 데이터가 아니며 참고용이다.
- `INDEX.csv`는 `in/bags_ext/bags_index.csv`를 개인 정보·도구 이름 없이 정리한 것이다.

## 기록 목록

| 분류 | bag | 길이 s | 종류 | 방향 | 쓸 수 있나 | 옆 파일 |
|---|---|---:|---|---|---|---|
| 0_old_code | `20261204T091104_b9fddc88` | 175.0 | 자율주행(분리 모드, V10 기본) | - | 예 | recorder |
| 0_old_code | `20261204T091531_61cbb0d3` | 33.5 | 자율주행(분리 모드, V10 기본) | - | 예 | recorder |
| 0_old_code | `20261204T102336_f3d4fa4d` | 44.3 | GCS 미션 주행 | - | 예 | recorder |
| 0_old_code | `20261204T102634_50bb7129` | 45.4 | GCS 미션 주행 | - | 예 | recorder |
| 1_teleop | `cam_20261204T182612` | 349.4 | 조종기 주행 + 카메라 | - | 예 | — |
| 1_teleop | `fwd_20261204T204355` | 358.8 | 조종기 주행 | 정방향 | 예(복구 후) | — |
| 1_teleop | `fwd_20261204T205801` | 225.1 | 조종기 주행 | 정방향 | 예 | — |
| 1_teleop | `rec_20261204T210342` | 334.5 | 조종기 주행 | - | 예 | — |
| 1_teleop | `rev_20261204T211239` | 49.7 | 조종기 주행 | 역방향 | 부분 | — |
| 1_teleop | `rev_20261204T212021` | 134.6 | 조종기 주행 | 역방향 | 예 | notes |
| 1_teleop | `rev_20261204T212958` | 282.7 | 조종기 주행 | 역방향 | 예 | sys, tegrastats |
| 1_teleop | `rev_20261204T214454` | 331.2 | 조종기 주행 | 역방향 → 정방향 | 예 | notes |
| 1_teleop | `teleop_20261204T192753` | 169.9 | 조종기 주행 | - | 예 | — |
| 2_sensor_measure | `rec_20261204T200006` | 53.3 | 수동 녹화 | - | 예 | — |
| 2_sensor_measure | `rec_20261204T200207` | 164.8 | 수동 녹화 | - | 예 | — |
| 2_sensor_measure | `rec_20261204T200603` | 265.7 | 수동 녹화 | - | 예 | — |
| 2_sensor_measure | `rec_20261204T203941` | 176.6 | 수동 녹화 | - | 예 | — |
| 3_spin_test | `spin_ccw_20261204T213552` | 103.2 | 제자리 회전 시험 | 반시계 | 예 | — |
| 3_spin_test | `spin_cw_20261204T213808` | 25.4 | 제자리 회전 시험 | 시계 | 예 | — |
| 4_v4_autonomous | `fwd_v4_20261204T222546` | 318.4 | V4 자율주행 | 정방향 | 예(문제 사례) | sys, tegrastats |
| 4_v4_autonomous | `fwd_v4_20261204T230704` | 65.2 | V4 자율주행 | 정방향 | 예 | sys |
| 4_v4_autonomous | `rev_v4_20261204T224028` | 239.6 | V4 자율주행 | 역방향 | 예(주의) | sys, tegrastats |
| 4_v4_autonomous | `v4_20261204T221725` | 264.1 | V4 자율주행 | - | 예 | sys, tegrastats |
| 4_v4_autonomous | `v4a_20261204T220558` | 111.7 | V4 보기(다른 세션) | - | 미확인 | — |
| 5_v4_failed | `fwd_v4_20261204T225745` | 38.7 | V4 출발 시도 | 정방향 | 아니오(OpenCR 자체 움직임 증거) | sys, tegrastats |
| 5_v4_failed | `fwd_v4_20261204T225914` | 243.8 | V4 자율주행 | 정방향 | 예(OpenCR 자체 움직임 사례) | sys |
| 5_v4_failed | `fwd_v4_20261204T230356` | 119.8 | V4 자율주행 | 정방향 | 아니오(odom 원점 문제) | sys |
| 5_v4_failed | `rev_v4_20261204T223206` | 365.0 | V4 자율주행 | 역방향 | 아니오 | sys, tegrastats |
| 5_v4_failed | `rev_v4_20261204T225510` | 104.3 | V4 출발 시도 | 역방향 | 아니오(OpenCR 자체 움직임 증거) | sys, tegrastats |

`fwd_20261204T204355`는 녹화가 중단되어 MCAP 끝 magic이 없다. `mcap.stream_reader`로 읽으면 메시지는 읽힌다.

## 토픽

| 묶음 | 토픽 | 타입 | 이 공유본 |
|---|---|---|---|
| 가. 영상 | `/camera/image_raw` | `sensor_msgs/msg/Image` | **뺌** (640×480 bgr8, 30 Hz) |
| 나. 큰 배열 | `/lf/perception/frame` | `PerceptionFrame` | 남김 (BEV 선/유효 마스크, 30 Hz) |
| 나. 큰 배열 | `/lf/map` | `nav_msgs/msg/OccupancyGrid` | 남김 (400×400 선 지도, 약 1 Hz) |
| 나. 큰 배열 | `/lf/map/patch` | `LineMapPatch` | 남김 (바뀐 지도 창) |
| 다. 작은 토픽 | `/imu` | `sensor_msgs/msg/Imu` | 남김 (20 Hz) |
| 다. 작은 토픽 | `/odom` | `nav_msgs/msg/Odometry` | 남김 (20 Hz) |
| 다. 작은 토픽 | `/cmd_vel` | `geometry_msgs/msg/Twist` | 남김 (조종기 직결 bag은 0개) |
| 다. 작은 토픽 | `/lf/cmd_vel_gated` | `geometry_msgs/msg/Twist` | V4 bag에 있음 |
| 다. 작은 토픽 | `/lf/pose` | `LfPose` | 남김 |
| 다. 작은 토픽 | `/lf/path` | `LinePath` | V4/GCS bag에 있음 |
| 다. 작은 토픽 | `/lf/odom0` | `nav_msgs/msg/Odometry` | 일부 V4 bag에 있음 |
| 다. 작은 토픽 | `/battery_state`, `/mission/*`, `/gcs/*` | — | 남김 |

정확한 토픽별 메시지 수와 바이트는 `experiments/real_bags_share/topic_table.csv`에 있다.

## 코드 버전과 설정

- V4 자율주행 bag: 팀 main `1f80e3e5` "V4(P3,J2,C2)" (PR #22 실물 판 노이즈 필터) + `config/real_board_a.yaml`(thin_open 3, comp_filter, board_mask, 시야 1.0 m). 분리 노드(perception/map/planning/control)와 미션 게이트로 START/KILL.
- 그 이전 bag: V10 기본 설정(`config/rule.yaml` + `config/robot.yaml`).
- 카메라 보정: V4는 `config/calib_real_1204.yaml`(fx 541, 피치 1.213 deg, `x_near` 0.35). 그 이전은 현장 보정 파일(피치 1.18 deg)을 썼다. 보정 파일 원본은 공유본에 넣지 않는다.
- 코드 커밋과 설정 파일 이름은 `experiments/real_bags_share/in/bags_ext/BAGS_INDEX.md`와 `bags_index.csv`에 원본이 있다(개인 정보 정리 후 공유).

## 재생

```bash
# bag 정보와 토픽 확인
ros2 bag info data/real_bags_20261204/4_v4_autonomous/fwd_v4_20261204T230704

# 재생 (영상이 없으므로 /camera/image_raw는 나오지 않는다)
ros2 bag play data/real_bags_20261204/4_v4_autonomous/fwd_v4_20261204T230704 --clock
```

- `use_sim_time`을 켜려면 `--clock`과 노드 파라미터를 맞춘다.
- 지도·판단 재생: `/lf/perception/frame` → `map_node`, `/lf/map/patch` 또는 `/lf/map` → `planning_node`.
- 제어 재생: `/lf/path`와 `/odom` → `control_node`. `/camera/image_raw`가 없으므로 `perception_node`는 돌릴 수 없다.
- 노드별 설정은 `docs/NODE_DEV_GUIDE.md`의 split 모드 절차를 따른다. `split.launch.py`는 인지 노드까지 같이 띄우므로, 기록된 프레임만으로 지도를 쌓을 때는 `map_node`를 단독으로 띄운다.
- `fwd_20261204T204355`는 끝이 잘려 있으므로 마지막 일부 메시지가 없을 수 있다.

## 크기와 한계

- 영상 제외 raw 4,764.3 MB, zstd 추정 116.1 MB. 영상+큰 배열 제외 raw 138.0 MB, zstd 추정 29.6 MB.
- 파일 하나 50 MB 초과 0개, 합계 300 MB 이하(zstd 추정). 자세한 표는 `experiments/real_bags_share/SIZE_TABLE.md`.
- zstd 값은 작은 bag 3개를 1회 다시 써서 얻은 비율로 계산한 **추정**이다. 공유 직전에 실제 재작성으로 확인한다.
- 원본 영상, 빈 bag 2개, 원본 외장하드 사본은 공유본에 넣지 않는다.

## 개인 정보

공유 전에 `experiments/real_bags_share/SIZE_TABLE.md` 8절 목록대로 정리한다.

- `run_metadata.json`의 호스트 이름·절대 경로를 지우거나 파일을 뺀다.
- recorder log, notes, `_info/`의 홈/컨테이너 경로와 디스플레이 주소를 상대 경로로 바꾼다.
- `BAGS_INDEX.md`/`bags_index.csv`의 도구 이름과 홈 경로를 정리한 `INDEX.csv`를 따로 만든다.
- 메시지의 `/gcs/recording_status.bag_path`는 컨테이너 내부 bag 경로다. 필요하면 재작성 시 bag 이름으로 바꾼다.

## 다시 재기

```bash
python experiments/real_bags_share/measure_bags.py
python experiments/real_bags_share/estimate_zstd.py <작은 bag 2–3개>
python experiments/real_bags_share/make_size_table.py
python experiments/real_bags_share/privacy_scan.py
```

`experiments/real_bags_share/tmp/`는 git에 넣지 않는다.
