# 실행 방법 (main 기준)

2026-12-03 기준. main 176097f에서 모든 실행을 돌려 확인했고, PR #18 병합 뒤(cef318a) 핵심 실행을 다시 확인했다(각 시험 표에 표시). 지금 주행 스택은 `line_follower` 패키지다. 제출 Docker(`src/line_follower/Dockerfile.submission`)의 기본 명령도 `ros2 launch line_follower line_follower.launch.py`다. `line_follower_bringup`의 `competition.launch.py`와 `docs/deployment.md`는 처음 기본 파이프라인(mission_manager, safety_guard …) 기준이라 지금 주행 스택이 아니다.

## 0. 공통

- 빌드 (개발 컨테이너 `rp/ros2:jazzy-lab`):
  ```bash
  colcon build --packages-up-to line_follower line_follower_control line_follower_gcs
  source install/setup.bash
  ```
- 20초 규칙: 바퀴는 launch 뒤 20초가 지나야 움직인다. 시뮬은 `start_delay`(기본 20 s), 실물은 `start_after`(기본 20 s)가 지킨다. 아래 시험 모든 실행에서 첫 0이 아닌 `/cmd_vel`은 21.9–23.3 s였다.
- 제어: `control:=python`이 기본이고 확정한 제어다. `control:=cpp`(C++ `local_path_controller`)는 선택 사항이며, 시뮬에서 아직 불안정하다(1.5절).
- 같은 컴퓨터에서 여러 실행을 동시에 띄울 때는 실행마다 `ROS_DOMAIN_ID`와 `GZ_PARTITION`을 다르게 준다.

## 1. Gazebo 시뮬레이션

### 1.1 노드 1개 (기본, 제출 Docker와 같은 실행)

```bash
ros2 launch line_follower line_follower.launch.py \
  [gui:=true|false] [control:=python|cpp] [mode:=rule|dl] [params:=<yaml>] [start_delay:=20.0] \
  [rtf:=1.0] [world:=<sdf>]
```

- `gui:=false`면 Gazebo 화면 없이 돈다(카메라 렌더링은 함).
- `params`는 `config/<mode>.yaml`을 **통째로 바꾼다**. 일부 키만 바꾸려면 원본을 복사해서 고친다.
- `rtf`: Gazebo 배속. 1.0 = 실시간(기본), 4.0 = 4배, 0 = 제한 없음. 원본 world는 그대로 두고 배속을 바꾼 사본을 만들어 쓴다. `start_delay`는 실제 시간으로 세므로 `rtf:=4.0`이면 로봇이 시뮬 시간 약 76 s에 출발한다. `rtf:=4.0` 1회 시험은 완주하지 못했다(1.5절).
- `world`: 다른 트랙 `.sdf`(기본 `worlds/line_track.sdf`).

### 1.2 split (노드 4개)

```bash
ros2 launch line_follower split.launch.py \
  [gui:=true|false] [control:=dummy|cpp|none] [planning:=dummy|none] [params_file:=<yaml>] \
  [rtf:=1.0] [world:=<sdf>]
```

- 인지·지도·판단·제어 노드를 따로 띄운다(params에 `use_path_map_node: true`면 `path_map_node`까지 5개). `dummy`가 지금의 Python 코드이고, `none`은 그 노드를 빼서 직접 만든 노드를 대신 띄울 때 쓴다(`docs/NODE_DEV_GUIDE.md`).
- 인지 지도 `/lf/map`(4 m × 4 m, 1 cm)은 split의 `map_node`에서만 나온다. 주기는 `grid_hz`(기본 2 Hz)다.
- params 파일의 `follower_node:` 부분이 네 노드에 모두 적용된다.

### 1.3 설정 바꾸기

- 판단을 judge로: launch 인자로는 못 바꾼다. `config/rule.yaml` 사본의 `follower_node: ros__parameters:` 아래에 `planner: judge`를 넣고 `params:=`(split은 `params_file:=`)로 준다. 기본은 rule 판단이다.
- 속도: `rule.yaml`은 `v_max` 0.25에 트랙 구간별 `speed_profile`(0.7 / 0.45 m/s)이 있어서 실제 최고 속도가 0.60–0.70 m/s다. 하드웨어 최고 속도 0.26 m/s를 넘는다. 하드웨어 기준으로 보려면 사본에서 `v_max: 0.26`, `speed_profile`의 속도 값을 모두 0.26으로 둔다.
- 대회용 설정 `config/competition.yaml`(PR #18, 선택): judge 판단 + Python PD(`pid_kp` 6, `pid_kd` 4) + `v_max` 0.25, `speed_profile: [0.0]`. 시뮬 launch에는 덮어쓰기 인자가 없으므로, `rule.yaml` 사본의 `follower_node:` 부분에 이 값들을 넣어 `params:=`로 준다. **Gazebo 공식 트랙에서는 아직 완주하지 못했다**(1.5절).
- `mode:=dl`: `dl.model_path`(ONNX 파일)와 onnxruntime이 있어야 한다. `config/dl.yaml`은 경로가 비어 있어서 그대로 실행하면 `follower_node`가 `perception 'dl' needs parameter dl.model_path` 오류로 바로 끝난다.

### 1.4 제출 Docker

```bash
docker build -f src/line_follower/Dockerfile.submission -t lf_submission .
docker run --rm -it --net=host -e ROS_DOMAIN_ID=<id> lf_submission \
  ros2 launch line_follower line_follower.launch.py gui:=false
```

- 화면을 보려면 `-e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix`에 X 인증(`-e XAUTHORITY=…`와 그 파일 마운트)이 필요하다. Docker 이미지로는 화면 없는 실행만 시험했다.

### 1.5 시험 결과 (2026-12-03, 공식 트랙, 랩 컨테이너)

main 176097f (RTF 0.88–1.0):

| 실행 | 결과 | 랩 | 최고 명령 속도 |
|---|---|---|---|
| `line_follower.launch.py gui:=false` | 완주 | 65.0 s | 0.67 m/s |
| 위 + `planner: judge` 사본 | 완주, `/lf/local_path` 나옴 | 62.8 s | 0.62 m/s |
| `split.launch.py gui:=false` | 완주, 노드 4개 | 63.7 s | 0.60 m/s |
| `line_follower.launch.py` (화면 켬) | Gazebo 화면과 주행 정상, 70 s에서 멈춤 | — | — |
| 제출 Docker (`gui:=false`) | 완주. 빌드 52 s, 이미지 5.0 GB | 76.7 s | 0.70 m/s |
| `line_follower.launch.py control:=cpp` | 2회 중 1회 완주. 1회는 첫 코너 뒤 되돌아가 6.4 m에서 결승으로 잘못 판정 | 90.2 s | 0.26 m/s |
| `split.launch.py control:=cpp` | 2회 모두 실패: 첫 코너에서 정지 1회, 6.5 m 잘못된 결승 판정 1회 | — | — |
| `mode:=dl` | 시작 안 됨 (위 1.3) | — | — |

main cef318a (PR #18 병합 뒤, V10 인지) 재확인:

| 실행 | 결과 | 랩 | 최고 명령 속도 |
|---|---|---|---|
| `line_follower.launch.py gui:=false` | 완주 (RTF 1.00) | 68.6 s | 0.57 m/s |
| `split.launch.py gui:=false` + GCS | 완주, 노드 4개. GCS 화면 갱신 3.0 Hz, 지도 2.0 Hz, 위치 정상 | 약 65 s | 0.69 m/s |
| 위 + `competition.yaml` 값을 넣은 사본 (`params:=`) | **2회 모두 실패**: 첫 코너(x 0.25–2.2 m)에서 제자리 회전하며 멈춤. 파라미터는 제대로 들어감(`pid_kp` 6.0, judge) | — | 0.25 m/s |
| `line_follower.launch.py gui:=false rtf:=4.0` | RTF 3.99. 1회 실패: x 3.1 m 근처 코너에서 멈춤 | — | 0.25 m/s |

전체 단위 테스트(`colcon test --packages-select line_follower line_follower_gcs line_follower_tests`): 273개, 실패 0.

## 2. 실제 주행 (Jetson Orin Nano + TurtleBot3 Waffle Pi)

### 2.1 이미지와 컨테이너

Jetson에서 빌드하고 실행한다. 자세한 내용은 `experiments/jetson/DEPLOY.md`.

```bash
docker build -f experiments/jetson/Dockerfile.jazzy-l4t -t line_follower:jazzy-l4t .
```

컨테이너는 `DEPLOY.md` 6장의 `docker run`(`--runtime nvidia --network host --ipc host --device /dev/video0`, `-e ROS_DOMAIN_ID=…`)으로 띄운다.

### 2.2 실행

```bash
ros2 launch line_follower robot.launch.py \
  [mode:=single|split] [control:=python|cpp] [extra_params:=<a.yaml>,<b.yaml>]
```

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `start_after` | 20.0 | 이 시간 전에는 `/cmd_vel`을 내는 노드가 바퀴를 움직이지 않는다 (규칙 R3) |
| `start_delay` | 2.0 | 센서 노드를 먼저 띄워 정지 상태에서 IMU 피치를 잰다 |
| `params_file` | `config/robot.yaml` | 파일을 **통째로 바꾼다**. 일부만 쓰면 나머지는 노드 기본값으로 돌아간다 |
| `extra_params` | (없음) | `robot.yaml` 위에 덮어쓴다(뒤 파일이 이김). 바꿀 키만 쓴다. 권장 |
| `control` | python | `cpp`면 C++ `local_path_controller` + `config/local_cpp.yaml` |
| `camera` | true | CSI 카메라 노드 (IMX219, 1640×1232@30 → 640×480) |
| `base` | true | 라이다 없이 TurtleBot3 베이스 드라이버(`turtlebot3_node`: `/odom`, `/imu`, `/cmd_vel`) |
| `dds_profile` | `config/fastdds_shm.xml` | Fast DDS 공유 메모리 16 MB. 없으면 Jetson 4노드에서 영상 3분의 1이 사라졌다 |

`robot.yaml`은 첫 주행용으로 `v_max` 0.12이고 `speed_profile`이 없다. 속도를 올릴 때는 `extra_params`로 준다. 0.26을 넘기지 않는다.

```yaml
# v026.yaml
follower_node:
  ros__parameters:
    v_max: 0.26
```

대회용 설정(PR #18)은 같은 방식으로 덮어쓴다. `$(ros2 pkg prefix …)`는 워크스페이스를 source한 셸에서 써야 한다. source 전이면 빈 경로가 되어 `extra_params: /share/... not found` 오류가 난다.

```bash
ros2 launch line_follower robot.launch.py \
  extra_params:=$(ros2 pkg prefix line_follower)/share/line_follower/config/competition.yaml
```

이 조합은 Gazebo에서 아직 완주하지 못했다(1.5절, 2.4절). 실물에서 쓰기 전에 원인을 확인하는 것이 좋다.

### 2.3 출발 전 확인 (`docs/REAL_ROBOT_TEST.md` 1장 요약)

- 로봇과 노트북의 `ROS_DOMAIN_ID`가 같다.
- `/camera/image_raw` 약 30 Hz, 640×480. `/odom` 20 Hz 이상. `/imu`는 베이스 드라이버에 따라 20 Hz일 수 있고 인지는 20–200 Hz에서 모두 동작한다. `/cmd_vel`이 보인다.
- 첫 주행은 0.10–0.15 m/s.
- 세팅: `docs/REAL_ROBOT_SETUP.md`, 체크리스트: `docs/REAL_ROBOT_TEST.md`.

### 2.4 로봇 없이 한 실행 시험 (2026-12-03)

main 176097f에서 `robot.launch.py camera:=false base:=false`를 Gazebo로 흉내 낸 로봇 위에서 돌렸다. 실물처럼 `/clock` 없이, 카메라·odom·IMU 메시지 시각을 실제 시계로 바꿔 다시 내보냈다(RTF 약 1.0). 카메라와 베이스 드라이버 자체는 시험하지 못했다.

| 항목 | 결과 |
|---|---|
| 노드 시작 | 노드 1개: `follower_node` 약 4 s (20 s까지 명령 0으로 대기). split: 센서 노드(perception·map) 약 4 s, planning·control 21.9 s |
| 첫 0이 아닌 `/cmd_vel` | 21.9–22.9 s (20 s 규칙 지킴) |
| `use_sim_time` | 모든 노드 false |
| `extra_params` (v026.yaml) | `v_max`만 0.26으로 바뀌고 `debug_image`, `start_hold_s` 18.0은 그대로. 명령이 `v_max`를 넘지 않음 |
| `mode:=split` (0.26) | 2회 모두 완주, 69.6 s |
| `control:=cpp` (0.26) | 1회 완주, 92.4 s |
| 노드 1개, Python (0.12 / 0.26) | 선 따라가기가 불안정: 0.12에서 3회 중 1회, 0.26에서 7회 중 3회 완주(완주 시 68–69 s) |

`robot.yaml` 파라미터를 시뮬 시간(`line_follower.launch.py`)으로 돌려도 0.26에서 3회 중 2회, 0.12에서 3회 중 1회 완주라, `robot.launch.py`나 흉내 방식 때문만은 아니다. 원인은 아직 확인하지 못했다.

main cef318a에서 `extra_params:=…/competition.yaml`로 1회 다시 돌렸다. 파라미터는 제대로 들어갔다(`v_max` 0.25, `pid_kp` 6.0, judge, `debug_image` true). 첫 명령은 22.3 s, 최고 0.25 m/s였다. 하지만 첫 코너(1.2, 1.1)에서 멈춰 240 s 안에 완주하지 못했다. 시뮬의 같은 설정과 같은 증상이고, 같은 조건에서 기본 `rule.yaml`은 완주하므로 V10 인지나 흉내 방식보다는 이 설정 조합(judge + PD) 쪽으로 보인다. judge와 PD 중 어느 쪽 때문인지는 아직 나눠 보지 않았다.

### 2.5 알려진 문제

- `competition.yaml`(judge + PD + 0.25 m/s)이 Gazebo 공식 트랙에서 완주하지 못한다: 시뮬 2회, 실물 흉내 1회 모두 첫 코너에서 멈춤. PR #18의 Isaac 결과(4맵 12/12)와 다르다.

- `dds_profile:=`(빈 값)로 프로필을 끌 수 없다. launch 설명과 달리 ros2 launch가 "malformed launch argument"로 거부한다. 끄려면 실행 전에 `FASTRTPS_DEFAULT_PROFILES_FILE`을 다른 프로필 파일로 export한다.
- `DEPLOY.md` 6장의 `restore_model:=`, `camera_topic:=`, `cmd_vel_topic:=`는 지금 `robot.launch.py`에 없는 인자다.
- Ctrl+C로 끄면 Python 노드가 `ExternalShutdownException`(judge 사용 시 `judge.publish_local_path`의 context invalid) traceback과 exit code 1을 남긴다. 주행 중에는 생기지 않는다.

## 3. GCS (개발용, 보기·녹화)

```bash
ros2 launch line_follower_gcs lf_gcs.launch.py \
  [rate_hz:=3.0] [camera:=raw|debug] [odom_fallback:=false] [record_on_start:=false] \
  [ui:=true] [use_sim_time:=true]
```

- 런타임 옆에서 같은 `ROS_DOMAIN_ID`로 띄운다. `lf_gcs_adapter`가 `/lf/pose`, `/lf/path`, `/lf/local_path`, `/cmd_vel`, `/lf/control/status`를 GCS 화면 형식으로 바꾸고, `/lf/map`을 지도 화면 맨 아래에 그린다. 화면 갱신은 `rate_hz`(기본 3 Hz)다.
- 인지 지도까지 보려면 split 실행을 쓰고 params에 `grid_hz: 3.0`을 넣는다(기본 2 Hz).
- Python 제어 노드 1개 실행은 `/lf/pose`와 지도를 내지 않는다(`control:=cpp`면 `/lf/pose`는 나온다). `odom_fallback:=true`면 `/odom` 위치를 쓴다. 판단 경로는 `planner: judge`일 때 보이고, 경로를 그린 카메라 화면은 `debug_image: true` + `camera:=debug`일 때 보인다.
- 실물: 노트북에서 `use_sim_time:=false`. 로봇 없이 한 실행 시험(2.4)에서 split + GCS가 3.000 Hz, 위치 정상으로 동작했다.
- 미션 시작·정지·KILL 버튼은 꺼져 있다(이 런타임에는 명령 서비스가 없다). ROS bag 녹화는 된다. 녹화는 로봇이 처음 움직여 실행 ID(`lf-<UTC 시각>`)가 생긴 뒤부터 시작할 수 있고, `record_on_start:=true`면 그때 자동으로 시작한다. 토픽 목록은 `tools/gcs/config/lf_record_topics.json`이다.
- 안전·후보 경로·인지 상태 칸은 이 런타임에서 재지 않으므로 '없음(STALE)'으로 나온다. 정상(OK)으로 보이지 않는다.
- 판단 경로는 0.2 s 이내의 로봇 위치로만 odom 좌표로 바꾼다(`transform_pose_max_age`). 위치가 그보다 오래되면 판단 경로를 그리지 않는다.
- `/gcs/map`이 2 s 넘게 안 오면 지도를 지우고 `MAP LOST`와 경과 시간을 표시한다.

## 4. 같이 볼 문서

- 노드와 토픽: `docs/NODE_DEV_GUIDE.md`, `docs/architecture/NODE_SPLIT.md`
- 실물: `docs/REAL_ROBOT_SETUP.md`, `docs/REAL_ROBOT_TEST.md`, `experiments/jetson/DEPLOY.md`
- C++ 제어: `docs/superpowers/specs/2026-12-02-local-path-control-design.md`
