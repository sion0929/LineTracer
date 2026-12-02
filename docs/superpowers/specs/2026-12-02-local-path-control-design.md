# 제어: 판단 local path를 받는 C++ 제어 노드 (`local_path_controller`)

2026-12-02 · 제어 파트 · 상태: 설계 확정(구현 전), 같은 날 Gazebo 측정(1.2장)으로 D8–D11 개정

## 0. 결정 사항

| # | 결정 |
|---|---|
| D1 | 제어 입력은 판단(judge)의 `/lf/local_path`(`LocalPath`)다. 판단 코드는 고치지 않는다(main 우선). |
| D2 | **EKF는 만들지 않는다.** 판단에 EKF는 없지만 기억·연결 경로(신뢰도 0.6)와 'open' 끝 예측(0.4→0.1)을 이미 준다. 제어는 그것을 그대로 쓴다. |
| D3 | 멈춤 대응은 두 가지다. (a) **메시지 멈춤**: 마지막 경로를 받은 시각의 자세로 내부 좌표계 O(3.1장: IMU 방향 + `/odom` 속도)에 고정해 추측 항법으로 계속 따라가고, 나이에 따라 감속·정지한다. (b) **선 놓침**: 저신뢰(예측) 점만 남으면 천천히 가고, 다 쓰면 정지·탐색한다. |
| D4 | 직선은 빠르게, 선회·급커브는 확실히 감속한다. 직선 속도는 거리 표(`speed_profile`)가 아니라 **경로 모양**(제동 포락선)으로 정한다. |
| D5 | 제어는 **C++ 별도 프로세스**(rclcpp, 100 Hz)로 만든다. 단일 노드와 4노드 분리 모드가 같은 노드를 쓴다. |
| D6 | 위치는 기존 C++ 패키지 `line_follower_control`이다. `Dockerfile.submission`이 `line_follower_interfaces`, `line_follower_control`도 빌드하게 바꾼다(제출 구성 변경, 팀 알림). |
| D7 | 기존 Python `controller: rule`은 그대로 둔다. 기본값도 `control:=python`으로 두고, C++이 bench에서 기준을 넘으면 기본값 변경을 팀과 정한다. |
| D8 | **방향은 `/imu`에서 얻는다.** 내부 좌표계 O는 원시 `/odom`이 아니라 IMU yaw + `/odom` 전진 속도 적분이다(1.2장: 바퀴가 미끄러져 `/odom` yaw가 틀린다). |
| D9 | **각속도 제한을 기본으로 켠다**(`yaw_acc_max` 1.5 rad/s²): 제동 상한 + 변화율 제한(7장). 차체 yaw rate는 약 2.2 rad/s²로만 바뀐다(1.2장). |
| D10 | 꼭짓점 거리로 미리보기를 줄이는 규칙(`corner_ld_shrink`)은 기본 켠다(7장). |
| D11 | 튜닝은 완벽 경로 oracle(시야 거리, ORACLE_LEVEL=1)로 decoy1000 학습 맵 12개에서 먼저 하고, 같은 맵의 judge 경로로 확인한다. Python 기준은 `speed_profile: []`(12장). |

## 1. 배경

- judge는 replan마다 `/lf/local_path`를 낸다(`planning/local_path.py`, `JudgePlanner.publish_local_path`). 단일 노드에서는 `/lf/path`를 내지 않는다(분리 모드 `planning_node`만 낸다).
- **`speed_limit`을 쓰는 곳이 아직 없다.** Python `RuleController`는 자기 속도를 계산한다. 이 노드가 첫 소비자다.
- 단일 `follower_node`는 SingleThreadedExecutor다. 카메라 콜백(인지 + 판단, 수십 ms)이 도는 동안 50 Hz 제어 틱이 밀린다. 제어를 별도 프로세스로 빼면 인지·판단이 느려지거나 멈춰도 제어 틱과 오도메트리 추적이 끊기지 않는다. Jetson Orin Nano에서 CPU 여유도 생긴다.

### 1.1 판단 `speed_limit` 확인 결과 (합성 경로, 기본 파라미터 v_max 0.25, a_lat 0.25, a_dec 0.3)

`speed_limit = max(v_min, min(v_max, 'open' 끝 제동 sqrt(v_min² + 2·a_dec·(길이 − 0.10)), 앞 0.8 m 최대 곡률의 sqrt(a_lat/κ)))`

| 상황 | 값 |
|---|---|
| 직선 0.2–0.45 m ('open') | 0.250 (v_max에서 잘림) |
| 직선 0.15 / 0.10 m ('open') | 0.199 / 0.060 |
| 원호 r 0.15 / 0.22 / 0.30 m | 0.193 / 0.234 / 0.250 |
| 직각 코너, 거리 0.05–0.78 m | 모두 0.138 |
| 직각 코너, 0.84 m 이상 | 0.250 |
| v_max 0.6, 직선 0.45 m 'open' | 0.456 |

의미:
1. 직선이 판단의 `v_max`(0.25)에서 잘린다. → C++ 모드 오버레이에서 `follower_node: v_max`를 `v_straight`(0.26, 하드웨어 최고 속도)로 올린다(판단 코드 그대로).
2. 곡률 제한이 거리와 무관한 계단이다(코너가 0.78 m 앞이든 0.05 m 앞이든 0.138). → 코너 위치에 맞춘 제동은 제어가 경로 점으로 계산한다.
3. 직각 코너 0.138 m/s는 S자 두 번째 코너 지나침(`experiments/planning/NOTES_FOR_TEAMS.md` 1장)을 막기에 부족할 수 있다. → 제어가 꼭짓점 앞 `corner_approach_v`까지 줄이고 제자리 선회한다.
4. 하한이 v_min이라 정지 요청이 없고, `valid_until`이 비어 있어 멈춤 중에도 값이 남는다. → 정지와 나이 감속은 제어 몫이다.

### 1.2 Gazebo 측정 (2026-12-02, D8–D11 근거)

- **차체 회전 응답:** Gazebo 계단 시험(TurtleBot3 Waffle Pi 모델, DiffDrive). 바퀴 `/odom`은 명령한 yaw rate를 곧바로 보고하지만, 실제 차체 yaw rate는 약 2.2 rad/s²로만 바뀐다(0 → 1.0 rad/s에 0.5 s, +1.5 → −1.5에 1.1 s). 바퀴가 미끄러져, 좌우 회전 몇 번 뒤 `/odom` yaw는 0.0°인데 실제 yaw는 79.8° 돌아 있었다. → D8(방향은 IMU), D9(각속도 제한).
- **완벽 경로 시험:** 개발용 oracle `experiments/oracle/run_oracle.py`, ORACLE_LEVEL=1(정답 중심선, 앞 0.85 m만), decoy1000 학습 맵 12개, Python rule 제어: judge 경로 1/12 완주 → 완벽 경로 5/12. 완벽 경로 실패 7개 중 5개는 같은 모습이다: 90° 코너에서 선회 명령 w = 2.5·α가 최대 3 rad/s, 차체는 약 2.2 rad/s²로 따라가고, 로봇이 앞으로 미끄러지는 동안 방향이 약 90° 지나치고, 반대 선회가 되풀이되어 선을 벗어난다.
- **Python 명령에 각속도 제한**(|w| ≤ sqrt(2·A·|α|), |w − w_prev| ≤ A·dt): A = 2.0 → 8/12, A = 1.5 → 9/12, 나빠진 맵 없음(불일치 4:0, McNemar p 0.125, 맵 12개뿐). → D9의 기본값 1.5.
- **`speed_profile`:** `rule.yaml`의 `speed_profile`은 공식 트랙 거리 표다. 튜닝 맵에서는 모양과 무관하게 7.2–10.1 m에서 0.7 m/s를 준다(완벽 경로 실패 하나가 0.7 m/s의 경사로). C++ 제어는 원래 쓰지 않는다(D4). 튜닝 맵의 Python 기준은 `speed_profile: []`로 돌린다(D11).
- **코너 미리보기 줄이기:** judge 경로 ablation에서 미리보기를 꼭짓점 거리로 줄이는 규칙(`corner_ld_min`)이 코너 지나침과 더 큰 조향을 낳았다. → D10(기본 끔).

## 2. 범위

- **한다:** C++ 제어 노드, 핵심 라이브러리(ROS 무관) + gtest, Python `follower_node`의 `control_external` 모드, launch 인자, 제출 Dockerfile, bench 프로파일, 멈춤 주입 시험, 튜닝용 개발 도구 `experiments/oracle/run_oracle_local.py`(완벽 경로로 `/lf/local_path`를 냄, 제출물에 들어가지 않음).
- **안 한다:** EKF, 판단 코드 변경, 장애물 회피, GCS 변경, `learned` 컨트롤러, Python `rule` 제어 변경.

## 3. 구조

```
[follower_node (Python, control_external: true)]         [분리 모드: perception / map / planning 노드]
   judge → /lf/local_path  LocalPath (로봇 기준, replan마다)      planning_node(judge) → /lf/local_path, /lf/path
           /lf/path        LinePath  (end_state, t_point)  ← 새로 발행     perception_node → /lf/pose
           /lf/pose        LfPose    (on_odom마다)          ← 새로 발행
   /cmd_vel 발행 안 함, /cmd_vel 구독해서 v_cmd / w_cmd 갱신(pose_at 외삽용)
   제어 틱은 prune()만 한다
                     │
[local_path_controller (C++, line_follower_control, 100 Hz)]
   /imu           → 내부 좌표계 O의 방향(yaw)과 각속도(외삽용)
   /odom          → O의 위치(twist.linear.x를 IMU 방향으로 적분). 둘 다 Python이 멈춰도 계속 들어온다
   /lf/pose       → Python 좌표계 P와 O 사이 변환 T_PO, travel / pitch_f / rocking
   /lf/local_path → 경로 버퍼(O 좌표로 고정)
   /lf/path       → end_state, t_point(P → O), local path가 없을 때의 대체 경로
   → 상태 머신 + 속도 계획 + 조향 → /cmd_vel (Twist)
   → /lf/control/status (std_msgs/String, 10 Hz, 디버그)
```

### 3.1 좌표계

- 내부 좌표계 O는 원시 `/odom`이 아니다(D8). 방향은 `/imu`(sensor_msgs/msg/Imu, SensorDataQoS, 이미 bridge됨·R1 허용) orientation의 yaw다. 식은 Python `node_core.on_imu`와 같다: `atan2(2(wz + xy), 1 − 2(y² + z²))`. 위치는 `/odom` 메시지마다 `twist.linear.x`를 그 IMU 방향으로 적분한다(dt는 `/odom` stamp 차이, 직전·현재 방향의 중간값으로, `node_core.on_odom`과 같음). 첫 `/odom` 메시지가 원점을 그 odom (x, y)에 둔다. `/odom`의 방향은 쓰지 않는다.
- 첫 `/imu`가 오기 전에는 `/odom` yaw로 대신하고 경고를 한 번 남긴다. IMU가 `/odom`보다 늦게 시작하면 그 순간의 방향 차이를 상수로 더해 O가 끊기지 않게 한다(보통은 IMU가 먼저 와서 0). 시각이 뒤로 가면(시뮬레이터 리셋) 원점을 다시 잡는다.
- 주행 중 `/imu`가 끊기면(`/odom` 갱신 때 최신 IMU 표본의 `header.stamp`가 0.5 s(고정값)보다 오래됨) 마지막 방향에서 `/odom` `twist.angular.z`를 적분해 방향을 잇고 경고를 한 번 남긴다(`imu stale, heading from odom`). IMU가 돌아오면 그 순간의 방향 차이를 새 상수로 잡아 IMU 방향으로 돌아간다(O는 끊기지 않음).
- 이 O 자세를 시각과 함께 2 s 동안 기록하고, 시각 t의 자세 `O(t)`는 보간한다. 마지막 표본 뒤로는 odom 전진 속도와 IMU `angular_velocity.z`(IMU가 끊긴 동안은 odom `angular.z`)로 최대 0.1 s 외삽한다.
- `/lf/pose`(시각 t, Python 자세 P(t))가 올 때마다 `T_PO = P(t) ∘ O(t)⁻¹`를 갱신한다. `/lf/pose`가 멈추면 마지막 `T_PO`를 유지한다.
- `LocalPath` 점(header.stamp `ts` 시각 로봇 기준) → `O(ts) ∘ p`로 O에 고정한다.
- `t_point`와 대체 경로(`/lf/path`, P 좌표) → `T_PO⁻¹`로 O에 옮긴다.
- 지나간 점은 RulePlanner.prune과 같은 규칙(다음 점이 더 가까우면 버림)으로 지운다.

## 4. 입력 해석

| 입력 | 쓰는 필드 | 해석 |
|---|---|---|
| `LocalPath` | `header.stamp`, `points[].x/y/source/confidence`, `speed_limit`, `mode` | **사용 점**: confidence ≥ `conf_usable`(0.5) = 본 선(1.0) + 기억·연결(0.6). **예측 점**: confidence < 0.5(판단의 'open' 끝 연장). 나이 = now − header.stamp |
| `LinePath` | `end_state`, `has_t_point`, `t_point`, `points` | 결승 판정. local path가 한 번도 오지 않았으면 `points`를 사용 점(신뢰도 1.0)으로 쓴다(`planner: rule`과 짝 비교용) |
| `LfPose` | `x, y, yaw, travel, pitch_f, rocking` | 좌표 변환, 언덕·흔들림 감속, 결승 로그의 주행 거리(`travel`, 8장) |
| `/odom` | `header.stamp`, `twist.linear.x`, `twist.angular.z`, 첫 메시지의 `pose.position`, 첫 `/imu` 전의 `pose.orientation` | O의 위치 적분(3.1), 현재 속도. 첫 `/imu` 전에는 방향·각속도 대신, `/imu`가 끊긴 동안은 `angular.z`로 방향 적분 |
| `/imu` | `header.stamp`, `orientation`, `angular_velocity.z` | O의 방향, 외삽용 각속도, 끊김 판정(3.1) |

`target_point`, `target_heading`은 쓰지 않는다(pure pursuit 목표는 속도에 따라 제어가 고른다). `segment_id`, `valid_until`, `capture_stamp`는 판단이 채우지 않는다.

## 5. 상태 머신

| 상태 | 들어가는 조건 | 주행 경로 | 속도 상한 |
|---|---|---|---|
| WAIT | 시작 후 `start_hold_s` 이내, 또는 경로를 아직 한 번도 못 받음 | — | 0 |
| TRACK | 나이 ≤ `t_stale`이고 앞쪽 사용 점 길이 ≥ `min_usable_len` | 경로 버퍼(사용 점 + 뒤에 예측 점) | 6장 그대로 |
| HOLD (메시지 멈춤) | 나이 > `t_stale`이고 앞쪽 사용 점 길이 ≥ `min_usable_len` | O에 고정된 마지막 경로 | `v_hold = max(v_min, v_prev_track · (1 − 나이/t_lost))` |
| PREDICT (선 놓침) | 앞쪽 사용 점 길이 < `min_usable_len`이고 예측 점이 남음 | 예측 점 | `v_predict · min(1, conf_target / 0.4)`, 최저 v_min |
| LOST | 앞에 점이 없음, 또는 나이 > `t_lost`, 또는 PREDICT로 간 거리 > `predict_max_dist` | — | 0, 그다음 탐색(8장) |
| DONE | 결승 도착 | — | 0 (계속) |

- `v_prev_track`: 마지막 TRACK 틱의 명령 속도. `conf_target`: pure pursuit 목표점의 신뢰도.
- 나이 > `t_stale`이면서 사용 점이 부족하면 PREDICT이고, HOLD 상한도 같이 적용한다(둘 중 작은 값). 디버그 상태 이름은 PREDICT.
- 어느 상태에서든 사용 점이 있는 새 경로(나이 ≤ `t_stale`)가 오면 TRACK으로 간다.
- 상태가 바뀔 때 INFO 로그를 한 줄 남긴다.

## 6. 속도 계획

명령 속도 v는 아래 값 중 최솟값이다. 그다음 가속 `a_acc`, 감속 `a_brake`(틱당 변화 제한)를 적용한다.

1. **제동 포락선(직선 가속 + 커브 감속):** 앞 경로(사용 점, 로봇에서 가까운 점부터)를 3 cm로 다시 뽑고, ±2점(12 cm) 방향 변화로 점마다 곡률 κᵢ를 구한다(판단의 `max_curvature`와 같은 방식).
   - `v_c(i) = clamp(sqrt(a_lat / κᵢ), v_min, v_straight)`
   - 끝점: 'open'(또는 뒤에 예측 점이 붙은 경로)이면 사용 점이 끝나는 곳에서 v_min까지 감속한다. 'len'(판단의 추적 길이 한도)은 선이 이어지므로 끝점 제한이 없다. 결승 T면 Python과 같이 `sqrt(2·a_dec·max(0, d_T − 0.01)) + 0.04`(결승 반경 안까지 들어가도록).
   - `v_env = min_i sqrt(v_c(i)² + 2·a_dec·max(0, sᵢ − brake_margin))` (sᵢ: 로봇에서 경로를 따라 잰 거리)
   - 최고 속도는 하드웨어 한계 0.26 m/s다(`local_cpp.yaml`의 `v_straight`, 판단 `v_max`도 같은 값).
   - 결과: 확인된 직선이 길면 `v_straight`까지 올라가고, 커브·시야 끝 앞에서 미리 줄인다. 시야가 약 0.45 m라 a_dec 0.3이면 감속 포락선만의 직선 상한은 약 0.52 m/s, a_dec 0.5면 약 0.67 m/s다. 이는 포락선만의 값이고, 실제 최고 속도는 하드웨어 한계 0.26 m/s로 잘린다.
2. **꼭짓점(급커브):** 앞 `corner_brake_reach` 안에서 `corner_win` 안에 방향이 `corner_turn_deg` 이상 꺾이는 점(Python `rule.find_vertex`와 같은 규칙)을 찾는다. `v ≤ sqrt(corner_approach_v² + 2·a_dec·max(0, d_v − corner_slow_dist))`
3. **판단 상한:** `use_planner_limit`가 참이면 `v ≤ speed_limit`(마지막으로 받은 값).
4. **기억 구간:** 제동 거리 안에 기억·연결 점(confidence < 0.99)이 있으면 `v ≤ v_memory`.
5. **상태 상한:** 5장(HOLD, PREDICT).
6. **선회 중:** `v ≤ a_lat / |ω_prev|`(ω_prev > 0.1일 때).
7. **언덕·흔들림:** `|pitch_f| > 3°`면 `v ≤ v_hill`. `rocking`이고 `rock_v_cap > 0`이면 `v ≤ rock_v_cap`(Python과 같음).

## 7. 조향

Python `RuleController`와 같은 규칙을 옮기고(corner_ld는 선택, 기본 끔), 각속도 제한을 더한다.

- 미리보기 거리 `ld = lookahead_min + lookahead_gain · v`. `corner_ld_shrink`가 참이고 꼭짓점이 그 안에 있으면 `ld = max(corner_ld_min, d_v)`(꼭짓점을 질러가지 않는다). **기본은 켬(D10):** 공식 트랙에서 완벽한 경로(ORACLE_LEVEL=1)로 C++ 제어기를 10회씩 돌린 결과 끄면 0/10(모두 9.22–9.26 m에서 선 이탈), 켜면 10/10(McNemar p 0.002)이고 평균 횡오차는 2.00 cm 대 1.12 cm였다. (예전 judge 경로 ablation에서는 줄이기가 코너 지나침을 낳았으나 그 결과는 이 측정으로 대체됐다. 1.2장.)
- 목표점: 경로에서 로봇과의 거리가 처음으로 ld 이상인 점. 없으면 마지막 점.
- `|α| > spin_alpha_deg`(60°)면 제자리 선회 시작(v = `corner_pivot_v`, ω = clamp(`spin_gain`·α, ±`corner_pivot_w`)). `|α| < corner_align_deg`(20°)가 될 때까지 유지한다(히스테리시스).
- 그 밖에는 `ω = 2·v·y / d²`.
- ω는 ±`omega_max`로 자른다.
- **각속도 제한(`yaw_acc_max`, 기본 1.5 rad/s², 0 = 끔, D9):** 위에서 자른 ω에, 목표를 향해 도는 모든 상태(TRACK·HOLD·PREDICT의 pure pursuit와 제자리 선회)에서 차례로 건다.
  - 제동 상한: `|ω| ≤ sqrt(2·yaw_acc_max·|α|)`, α = 조향 목표의 로봇 기준 방위. 목표를 바라볼 때 차체가 회전을 멈출 수 있다.
  - 변화율 제한: `|ω − ω_prev| ≤ yaw_acc_max·dt`, ω_prev = 제어의 직전 출력 ω.
  - 탐색 회전(경로 없음, 8장)은 변화율 제한만 쓴다.
  - 정지 출력(결승 DONE, 입력 끊김으로 LOST에 들어간 뒤의 정지, 시작 대기 WAIT, 종료 시 0 Twist)은 곧바로 0이고 ω_prev를 0으로 되돌린다.
  - 근거(1.2장): 차체 yaw rate는 약 2.2 rad/s²로만 바뀌어, 제한 없는 선회 명령은 방향을 약 90° 지나친다. Python 명령에 같은 제한을 걸면 완벽 경로 5/12 → 9/12(A = 1.5).

### 안정도 상태 (`stab_gate`, 기본 끔)

Gazebo에서 코너를 나오며 가속할 때 오버슈트가 보였다. 기존 상한 `v ≤ a_lat/|ω_prev|`는 조향이 줄자마자 풀려, 아직 흔들리거나 정렬되지 않았는데 속도를 올린다. 그래서 틱마다 불안정도 S를 두고 가속을 막는다(조향 목표 `tgt`를 구한 직후, 가속 제한 전에 계산).

- 순간값 `S_raw = max(v_prev·|ω_prev| / stab_a_ref, (|α| / stab_alpha_ref_deg)·min(1, v_prev / stab_heading_v_ref))`, α = 조향 목표 방위. 방위 항에 속도 가중을 둔 이유: 공식 트랙 완벽 경로에서 게이트가 코너 근처 10–20° 방위 오차 때문에 기어가는 속도에서도 S ≥ 0.5를 유지해 랩이 102.5 → 129.8 s로 늘었다(0.1 m/s 미만 시간 22 → 75 s). 기어갈 때의 방위 오차는 불안정 위험이 아니다.
- 필터: 오를 때는 즉시, 내릴 때는 속도에 따른 시정수. `τ = stab_tau_low + (stab_tau_high − stab_tau_low)·clamp(v_prev/v_straight, 0, 1)`, `S = max(S_raw, S_prev·exp(−dt/τ))`. 느리면 빨리 안정으로 돌아오고, 빠르면 천천히 돌아온다.
- 상태와 속도 규칙(`stab_gate`가 참일 때만; 바닥 `min(v_min, vt)`과 `v ≥ v_prev − a_brake·dt`는 그대로):
  - STABLE `S < stab_lo`: 그대로(`a_acc`로 가속).
  - SETTLING `stab_lo ≤ S < stab_hi`: 가속 없음, `v = max(min(v_min, vt), min(vt, v_prev))`.
  - UNSTABLE `S ≥ stab_hi`: 감속, `v = max(min(v_min, vt), min(vt, v_prev − stab_dec·dt))`.
- **자유 속도 구간:** 게이트 규칙 뒤에 `v = max(v, min(vt, v_prev + a_eff·dt, stab_v_free))`(`a_eff`는 `a_acc` 또는 `len_speed`의 길이 배율 가속), `v ≥ v_prev − a_brake·dt` 제한 앞에서. `stab_v_free` 아래에서는 정상 가속하고, UNSTABLE 감속도 `stab_v_free`에서 멈춘다. `stab_v_free = 0`이면 구간 없음.
- TRACK/HOLD/PREDICT 주행에만 적용. 제자리 선회(`v = corner_pivot_v`)와 정지 출력은 그대로이고, `halt()`(WAIT/DONE)는 S를 0으로 되돌린다.
- S와 상태는 게이트가 꺼져 있어도 계산해 `Command`와 `/lf/control/status`(` stab=0.62(settling)`)에 낸다.

**경로 길이 속도 규칙(`len_speed`, 기본 끔, 비교군 ③):** L = 사용 길이(`usable_len`). 속도 상한 `vt = min(vt, max(v_min, (L − len_L0)/len_T))`, 가속 `a_eff = a_acc·clamp(L/len_acc_full, len_acc_min_frac, 1)`.

## 8. 시작 · 결승 · 탐색

- **시작:** launch의 20초 지연(R3)은 그대로다. 노드 안에서 첫 `/odom` 뒤 `start_hold_s` 동안 0을 낸다.
- **결승:** `t_point`를 로봇 기준으로 옮겨 `x < 0.01`이고 거리 < `finish_radius`(0.15)면 DONE이다. `reached finish, stopping (driven X m)` 로그를 남기고 이후 0만 낸다. X는 마지막으로 받은 `/lf/pose`의 `travel`(소수 둘째 자리)로, Python `node_core`가 같은 로그에 쓰는 `self.travel`과 같은 값이다(노드가 따로 적분하지 않는다).
- **탐색(LOST):** 먼저 정지한다. 그다음 마지막으로 돌던 쪽(|ω| > 0.05였던 부호, 없으면 마지막 경로 끝 곡률의 부호, 그것도 없으면 왼쪽)으로 `search_w`(0.8 rad/s) 제자리 회전한다(0에서 `yaw_acc_max` 변화율 제한으로 올린다, 7장). `search_creep` > 0이면 그 거리만큼 먼저 v_min으로 직진한다.
- **종료:** 노드가 내려갈 때 0 Twist를 한 번 낸다.

## 9. Python 쪽 변경 (공용 파일, 팀 알림)

| 파일 | 변경 |
|---|---|
| `node_core.py` | 파라미터 `control_external`(bool, 기본 false) 선언. `ControlLoop.control()`은 external이면 `prune()`만 하고 돌아간다 |
| `follower_node.py` | external이면: `/cmd_vel` 구독 → `v_cmd`, `w_cmd`. on_odom 뒤 `/lf/pose` 발행(분리 모드 `perception_node`와 같은 내용). replan 뒤 `/lf/path` 발행(`split/codec.make_path` 재사용). 종료 시 0 Twist를 내지 않음 |
| `launch/line_follower.launch.py`, `robot.launch.py`, `split.launch.py` | 인자 `control:=python|cpp`(기본 python). cpp면 C++ 노드를 같은 지연으로 띄우고 `control_external: true`를 넘긴다. 분리 모드는 Python `control_node` 대신 C++ 노드 |
| `package.xml` (line_follower) | `exec_depend line_follower_control` |
| `config/local_cpp.yaml` (새 파일) | 오버레이: `follower_node: planner: judge, control_external: true, v_max: 0.26` + `local_path_controller:` 파라미터 |
| `src/line_follower/Dockerfile.submission` | `src/line_follower_interfaces`, `src/line_follower_control`도 COPY하고 빌드 |
| `src/line_follower_tests/test/test_static_policy.py` | `test_only_safety_guard_publishes_cmd_vel`가 "C++ 중 `/cmd_vel` 발행은 `safety_guard_node.cpp`뿐"을 강제한다(옛 설계 §4.2). 허용 목록에 `local_path_controller_node.cpp`를 추가한다. 정책 변경이므로 팀에 알린다. 지금도 Python `follower_node`는 `/cmd_vel`을 직접 발행한다 |

## 10. C++ 패키지 (`line_follower_control`)

| 파일 | 내용 |
|---|---|
| `include/line_follower_control/local/geometry.hpp` | Pose2, 변환, 다시 뽑기, 곡률, 꼭짓점 찾기 |
| `include/.../local/path_buffer.hpp` + `src/local/path_buffer.cpp` | O 자세 계산(`DeadReckoner`: IMU 방향 + odom 속도, 3.1)과 기록(`PoseHistory`), T_PO, LocalPath·LinePath 고정, prune, 앞쪽 사용·예측 길이 |
| `include/.../local/speed_planner.hpp` + `.cpp` | 6장 |
| `include/.../local/tracker.hpp` + `.cpp` | 5·7·8장. 입력: 버퍼, 시각, 자세 정보. 출력: (v, ω, 상태, 디버그 값) |
| `include/.../local/local_path_controller_node.hpp` + `src/local/local_path_controller_node.cpp` | 노드 클래스: 구독(`/odom`, `/imu`, `/lf/*`)·발행, 파라미터, 100 Hz 타이머, 틱 주기 p50/p95 10 s마다 로그, 멈춤 주입 |
| `src/local_path_controller_main.cpp` | `main()`: 노드 실행, 종료 직전 0 Twist(pre-shutdown 콜백) |
| `test/test_local_*.cpp` | gtest |
| `CMakeLists.txt`, `package.xml` | `local_control` 라이브러리, 실행 파일 `local_path_controller`, `std_msgs`·`sensor_msgs` 의존 추가 |

핵심 라이브러리는 ROS 헤더를 쓰지 않는다(시각은 double 초, 점은 구조체). 노드만 rclcpp를 안다.

## 11. 파라미터 (`local_path_controller`, 기본값)

| 이름 | 기본 | 뜻 |
|---|---|---|
| `control_rate_hz` | 100 | 제어 주기 |
| `v_straight`, `v_min` | 0.26 (yaml; 코드 기본 0.6), 0.06 | 최고 / 최저 속도 [m/s]. 0.26은 하드웨어(TurtleBot3 Waffle Pi) 최고 속도라 시뮬레이션도 넘지 않는다 |
| `a_acc`, `a_dec`, `a_brake` | 0.6, 0.3, 0.8 | 가속 / 포락선 감속 / 틱당 최대 감속 [m/s²] |
| `a_lat` | 0.25 | 횡가속 [m/s²] |
| `brake_margin` | 0.10 | 포락선 여유 [m] |
| `omega_max` | 3.0 | [rad/s] (Python과 같음) |
| `yaw_acc_max` | 1.5 | 각속도 제한 [rad/s²]: 제동 상한 + 변화율 제한(7장), 0 = 끔 |
| `lookahead_min`, `lookahead_gain` | 0.10, 0.30 | |
| `corner_turn_deg`, `corner_win`, `corner_brake_reach` | 50, 0.06, 0.6 | 꼭짓점 |
| `corner_approach_v`, `corner_slow_dist`, `corner_ld_min` | 0.06, 0.12, 0.03 | |
| `corner_ld_shrink` | true | 미리보기를 꼭짓점 거리(최소 `corner_ld_min`)로 줄이기(7장), 기본 켬 |
| `spin_alpha_deg`, `corner_align_deg`, `spin_gain`, `corner_pivot_w`, `corner_pivot_v` | 60, 20, 2.5, 1.0, 0.0 | 선회 |
| `conf_usable` | 0.5 | 사용 점 신뢰도 하한 |
| `v_memory`, `v_predict`, `predict_max_dist` | 0.18, 0.10, 0.45 | |
| `t_stale`, `t_lost` | 0.15, 1.0 | 멈춤 판정 [s] |
| `min_usable_len` | 0.05 | [m] |
| `use_planner_limit` | true | |
| `v_hill`, `rock_v_cap` | 0.30, 0.0 | |
| `start_hold_s`, `finish_radius` | 0.0, 0.15 | |
| `search_w`, `search_creep` | 0.8, 0.0 | |
| `stab_gate` | false | 안정도 상태로 가속 제한(7장), 벤치에서 켜고 끄며 비교 |
| `stab_a_ref`, `stab_alpha_ref_deg` | 0.25, 20 | S = 1 기준: v·\|ω\| [m/s²], 목표 방위 [°] |
| `stab_lo`, `stab_hi` | 0.5, 1.0 | STABLE / SETTLING / UNSTABLE 경계 |
| `stab_tau_low`, `stab_tau_high` | 0.2, 1.0 | S가 내려가는 시정수 [s]: 정지 / `v_straight` |
| `stab_dec` | 0.3 | UNSTABLE 감속 [m/s²] |
| `stab_heading_v_ref` | 0.2 (yaml; 코드 기본 0.3) | 방위 항 속도 가중 `min(1, v/이 값)` [m/s] |
| `stab_v_free` | 0.10 (yaml; 코드 기본 0.15) | 이 속도 아래에서는 게이트가 가속을 막지 않음 [m/s], 0 = 끔 |
| `len_speed` | false | 경로 길이 속도 규칙(비교군 ③) |
| `len_L0`, `len_T`, `len_acc_full`, `len_acc_min_frac` | 0.15, 1.0, 0.8, 0.25 | 속도 상한 `(L−L0)/T`, 가속 배율 `L/len_acc_full`(최소 비율) |
| `test_drop_period_s`, `test_drop_len_s` | 0, 0 | 멈춤 주입(시험 전용): 주기마다 길이만큼 `/lf/local_path`, `/lf/path`, `/lf/pose`를 버린다 |

## 12. 시험

**단위(gtest, 먼저 작성):**
- path_buffer: DeadReckoner — 방향은 IMU, 위치는 odom 전진 속도 적분(미끄러지는 odom 자세·방향은 무시), 첫 메시지가 원점, 첫 IMU 전에는 odom yaw, IMU가 늦게 와도 O가 끊기지 않음, 시각이 뒤로 가면 다시 시작, IMU가 0.5 s 넘게 끊기면 odom angular.z 적분 → IMU가 돌아오면 끊김 없이 IMU 방향. 0.2 s 늦은 LocalPath가 그 시각 자세로 O에 정확히 고정(오차 < 1 mm). T_PO로 t_point 변환. prune. 사용·예측 길이.
- speed_planner: 0.45 m 직선 'open' → `sqrt(v_min² + 2·0.3·0.35)` ±1 %. 0.8 m 직선 'len' → v_straight. 0.3 m 앞 직각 꼭짓점 → 꼭짓점에서 ≤ corner_approach_v가 되도록 감속. 원호 r 0.22 → sqrt(0.25·0.22). 판단 상한 적용. 가속·감속 제한.
- tracker: 가짜 시계로 WAIT→TRACK→HOLD→LOST, TRACK→PREDICT→LOST, 복귀. HOLD 감속 곡선. 선회 히스테리시스. 결승 정지. 탐색 방향. 각속도 제한: 목표 방향이 계단으로 바뀌어도 틱마다 `|ω − ω_prev| ≤ yaw_acc_max·dt`, 주어진 α에서 제동 상한 `sqrt(2·yaw_acc_max·|α|)`, 정지 출력(LOST 진입, DONE)은 곧바로 0이고 그 뒤 탐색 회전은 0부터 변화율 제한, `yaw_acc_max` 0이면 예전 출력. `corner_ld_shrink`: 켜면(기본) 꼭짓점까지 줄고, 끄면 줄지 않는다. 안정도 상태: 방위 항은 속도에 비례해 가중(25° 목표: v 0.06에서 S ≈ 0.25, v ≥ 0.3에서 ≥ 1.25), `stab_v_free` 아래에서는 UNSTABLE에서도 `a_acc`로 가속해 `stab_v_free`에서 멈추고 위에서 내려오는 감속도 거기서 멈추며 0이면 예전 규칙. 기본 꺼짐, SETTLING은 가속 없음, UNSTABLE은 `stab_dec·dt`씩 감속(바닥 `min(v_min, vt)`), 같은 S에서 시정수가 속도에 따라 달라 느릴수록 빨리 풀림, 25° 방위 오차(선회 임계 아래)는 S ≥ 1.25로 가속 없음, `halt()`가 S를 0으로. 길이 규칙: 상한 `(L−L0)/T`와 가속 `L/len_acc_full`(최소 비율)은 `len_speed`가 켜졌을 때만.

**Python(pytest):** `control_external`이면 `/cmd_vel`을 내지 않고, `/lf/path`·`/lf/pose`를 내며, 받은 `/cmd_vel`로 `v_cmd`가 바뀌고, `prune()`은 계속 돈다. external false면 지금과 같다.

**ROS 왕복:** C++ 노드에 합성 `/imu` + `/odom` + `/lf/local_path`를 주면 0이 아닌 `/cmd_vel`이고 방향은 `/imu`에서 온다. 입력을 끊으면 `t_lost` 안에 0으로 떨어진다.

**Gazebo bench (R8: 튜닝 맵으로 비교, 최종 확인 세트는 마지막에만):**
- 튜닝 맵: decoy1000 학습 맵 12개 `decoy_0003 0039 0042 0052 0067 0069 0091 0120 0128 0137 0145 0149`(`gen_tiles --n 250 --start 0 --seed 1000 --decoys 3 --prefix decoy`로 `experiments/worlds/suites/decoy1000/part0/`에 생성).
- 기준: Python rule 제어, `speed_profile: []`(거리 표는 공식 트랙 전용, 1.2장. ROS 인자로는 빈 배열 타입을 정할 수 없어 노드 기본값과 같은 `-p speed_profile:=[0.0]` = 3개 묶음 0개를 준다). 비교: C++ 제어. 맵마다 짝지어 각 10회 이상, 완주 McNemar p와 진행 거리 Wilcoxon p를 보고한다.
- 1단계(튜닝): 완벽 경로 oracle, 시야 거리(ORACLE_LEVEL=1). 개발 전용 `experiments/oracle/run_oracle_local.py`(`run_oracle.OracleNode`의 하위 클래스)가 oracle 경로를 정한 뒤 judge의 `publish_local_path()`로 `/lf/local_path`를 낸다. `run_oracle.OracleNode`는 `node.replan`을 덮어써서 보통의 judge replan(local path를 내는 곳)이 oracle에서는 돌지 않기 때문이다. oracle은 완벽한 인지를 뜻하므로 oracle 경로의 점은 모두 본 점(신뢰도 1.0)으로 낸다: judge는 카메라 지도 선이 1.5 cm 안에 없는 점을 기억 점(0.6)으로 표시하는데(`JudgePlanner._near_line`), 그러면 카메라 시야 너머 oracle 점에 C++의 `v_memory` 상한이 걸린다. 그래서 `OracleLocalNode`가 planner 인스턴스의 `_near_line`만 모든 점에 참을 돌려주게 바꾼다(`judge.py`는 그대로). C++ 모드 오버레이(`control_external: true`)로 C++ 노드가 주행한다(bench의 `run_user.py`처럼 이 도구가 C++ 노드를 함께 띄우고, `/lf/path`(끝 상태 + 결승 T)도 낸다). 정답을 읽으므로 제출물에는 절대 넣지 않는다. C++ 파라미터는 여기서 정한다.
- 2단계: 같은 짝을 judge 경로(실제 파이프라인)로 같은 맵에서.
- 참고: irregular / corner_repeat(판단 팀 튜닝 맵). 조정 근거로는 쓰지 않는다.
- bench `--jobs` ≤ 7 (컨테이너당).
- 멈춤 주입: 같은 맵에서 C++ `test_drop 3 s / 0.3 s` vs 주입 없음.
- 틱 주기: C++ 노드 p50/p95, 기준(Python 제어 틱) p50/p95.
- 최종 확인(설정 확정 후 1회): 공식 트랙 ×10, judge 판단, Python rule(`rule.yaml` 그대로) 대 C++ 모드, 그리고 `experiments/control/render_compare.py` 좌우 영상(왼쪽 Python, 오른쪽 C++). 공식 트랙, 평가 seed 0–39, decoy 시험 맵 950–999는 최종 확인에만 쓴다(R8).

**성공 기준:**
1. 튜닝 맵(1단계 완벽 경로, 2단계 judge 경로 각각) 완주율이 기준보다 나쁘지 않고(McNemar로 유의하게 나쁘지 않음, 진행 거리 Wilcoxon p도 함께 보고), 평균 진행 속도는 기준보다 빠르다.
2. 멈춤 주입 완주율 ≥ 주입 없음의 90 %.
3. C++ 틱 주기 p95 ≤ 12 ms.
4. 최종 확인: 공식 트랙 ≥ 9/10, 랩 시간 < 기준(judge + Python 62.7 s, 2026-12-01 README).
5. CI 5단계 로컬 통과(R9). 제출 Dockerfile 빌드 통과.

## 13. 팀에 알릴 것

- **공용 파일 변경:** `follower_node.py`, `node_core.py`, launch, `package.xml`, `Dockerfile.submission`(9장). 기본 동작(`control:=python`)은 그대로다.
- **정책 시험 변경:** `/cmd_vel`을 발행하는 C++ 노드 허용 목록에 `local_path_controller_node.cpp` 추가.
- **판단 팀 요청(이번 작업 밖):**
  1. 점마다 목표 속도나 코너까지 거리(NOTES 5장 제안)가 오면 제어의 꼭짓점 탐색을 대신할 수 있다.
  2. `valid_until`, `capture_stamp`를 채워 주면 나이 계산이 정확해진다.
  3. `speed_limit`이 노드 `v_max`를 상한으로 쓴다. C++ 모드는 오버레이로 0.26(하드웨어 최고 속도)을 준다.

## 14. 위험

| 위험 | 대응 |
|---|---|
| `follower_node: v_max: 0.26`이 판단의 다른 동작을 바꿀 수 있음 | 확인함(2026-12-02): 제어 플러그인 밖에서 `v_max`는 judge의 `speed_limit` 계산(`judge.py:163`)에만 쓰인다. external 모드에서는 Python 제어가 돌지 않으므로 영향은 `speed_limit`뿐이다 |
| `/lf/pose`(P)와 O의 차이 | T_PO를 `/lf/pose`마다 갱신하므로 짧은 구간의 상대 이동만 O에 의존한다. O의 방향은 IMU라 바퀴 미끄러짐에 흔들리지 않는다(D8) |
| 선회 중 바퀴 미끄러짐(1.2장: `/odom` yaw 0.0° 대 실제 79.8°), 방향 지나침 | 방향은 IMU(D8), 각속도 제한 `yaw_acc_max` 1.5(D9), 선회 속도 상한 `corner_pivot_w` 1.0 |
| `/imu`가 `/odom`보다 늦게 옴 | 첫 `/imu` 전에는 `/odom` yaw로 대신하고 경고를 한 번 남긴다. IMU가 시작하면 그 순간의 차이를 상수로 더해 O가 끊기지 않는다(3.1) |
| 주행 중 `/imu`가 끊김 | 최신 IMU 표본이 0.5 s보다 오래되면 마지막 방향에서 `/odom` `angular.z`를 적분하고 `imu stale, heading from odom` 경고를 한 번 남긴다(그동안은 바퀴 미끄러짐이 방향에 들어간다). IMU가 돌아오면 새 상수로 끊김 없이 IMU 방향으로 돌아간다(3.1) |
| 개발용 oracle(`run_oracle_local.py`)이 정답을 읽음 | `experiments/oracle/`에만 둔다. 제출 Dockerfile은 `src/`의 패키지만 복사한다. 완벽 경로에서 정한 파라미터는 judge 경로(12장 2단계)로 다시 확인한다 |
| 시야 거리 때문에 직선 고속 이득이 작을 수 있음 | `a_dec`를 튜닝 맵에서 함께 튜닝한다. 이득이 없으면 v_straight를 낮춘다 |
| 제출 Dockerfile 변경 | CI의 competition build와 `Dockerfile.submission` 빌드를 둘 다 확인한다 |
