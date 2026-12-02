# 제어: 판단 local path를 받는 C++ 제어 노드 (`local_path_controller`)

2026-12-02 · 제어 파트 · 상태: 설계 확정(구현 전)

## 0. 결정 사항

| # | 결정 |
|---|---|
| D1 | 제어 입력은 판단(judge)의 `/lf/local_path`(`LocalPath`)다. 판단 코드는 고치지 않는다(main 우선). |
| D2 | **EKF는 만들지 않는다.** 판단에 EKF는 없지만 기억·연결 경로(신뢰도 0.6)와 'open' 끝 예측(0.4→0.1)을 이미 준다. 제어는 그것을 그대로 쓴다. |
| D3 | 멈춤 대응은 두 가지다. (a) **메시지 멈춤**: 마지막 경로를 받은 시각의 자세로 odom에 고정해 오도메트리로 계속 따라가고, 나이에 따라 감속·정지한다. (b) **선 놓침**: 저신뢰(예측) 점만 남으면 천천히 가고, 다 쓰면 정지·탐색한다. |
| D4 | 직선은 빠르게, 선회·급커브는 확실히 감속한다. 직선 속도는 거리 표(`speed_profile`)가 아니라 **경로 모양**(제동 포락선)으로 정한다. |
| D5 | 제어는 **C++ 별도 프로세스**(rclcpp, 100 Hz)로 만든다. 단일 노드와 4노드 분리 모드가 같은 노드를 쓴다. |
| D6 | 위치는 기존 C++ 패키지 `line_follower_control`이다. `Dockerfile.submission`이 `line_follower_interfaces`, `line_follower_control`도 빌드하게 바꾼다(제출 구성 변경, 팀 알림). |
| D7 | 기존 Python `controller: rule`은 그대로 둔다. 기본값도 `control:=python`으로 두고, C++이 bench에서 기준을 넘으면 기본값 변경을 팀과 정한다. |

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
1. 직선이 판단의 `v_max`(0.25)에서 잘린다. → C++ 모드 오버레이에서 `follower_node: v_max`를 `v_straight`(0.6)로 올린다(판단 코드 그대로).
2. 곡률 제한이 거리와 무관한 계단이다(코너가 0.78 m 앞이든 0.05 m 앞이든 0.138). → 코너 위치에 맞춘 제동은 제어가 경로 점으로 계산한다.
3. 직각 코너 0.138 m/s는 S자 두 번째 코너 지나침(`experiments/planning/NOTES_FOR_TEAMS.md` 1장)을 막기에 부족할 수 있다. → 제어가 꼭짓점 앞 `corner_approach_v`까지 줄이고 제자리 선회한다.
4. 하한이 v_min이라 정지 요청이 없고, `valid_until`이 비어 있어 멈춤 중에도 값이 남는다. → 정지와 나이 감속은 제어 몫이다.

## 2. 범위

- **한다:** C++ 제어 노드, 핵심 라이브러리(ROS 무관) + gtest, Python `follower_node`의 `control_external` 모드, launch 인자, 제출 Dockerfile, bench 프로파일, 멈춤 주입 시험.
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
   /odom          → 내부 좌표계 O(원시 odom). Python이 멈춰도 계속 들어온다
   /lf/pose       → Python 좌표계 P와 O 사이 변환 T_PO, travel / pitch_f / rocking
   /lf/local_path → 경로 버퍼(O 좌표로 고정)
   /lf/path       → end_state, t_point(P → O), local path가 없을 때의 대체 경로
   → 상태 머신 + 속도 계획 + 조향 → /cmd_vel (Twist)
   → /lf/control/status (std_msgs/String, 10 Hz, 디버그)
```

### 3.1 좌표계

- 내부 좌표계는 원시 `/odom`(O)이다. `/odom` 자세를 시각과 함께 2 s 동안 기록하고, 시각 t의 자세 `O(t)`는 보간한다. 마지막 메시지 뒤로는 그 twist로 최대 0.1 s 외삽한다.
- `/lf/pose`(시각 t, Python 자세 P(t))가 올 때마다 `T_PO = P(t) ∘ O(t)⁻¹`를 갱신한다. `/lf/pose`가 멈추면 마지막 `T_PO`를 유지한다.
- `LocalPath` 점(header.stamp `ts` 시각 로봇 기준) → `O(ts) ∘ p`로 O에 고정한다.
- `t_point`와 대체 경로(`/lf/path`, P 좌표) → `T_PO⁻¹`로 O에 옮긴다.
- 지나간 점은 RulePlanner.prune과 같은 규칙(다음 점이 더 가까우면 버림)으로 지운다.

## 4. 입력 해석

| 입력 | 쓰는 필드 | 해석 |
|---|---|---|
| `LocalPath` | `header.stamp`, `points[].x/y/source/confidence`, `speed_limit`, `mode` | **사용 점**: confidence ≥ `conf_usable`(0.5) = 본 선(1.0) + 기억·연결(0.6). **예측 점**: confidence < 0.5(판단의 'open' 끝 연장). 나이 = now − header.stamp |
| `LinePath` | `end_state`, `has_t_point`, `t_point`, `points` | 결승 판정. local path가 한 번도 오지 않았으면 `points`를 사용 점(신뢰도 1.0)으로 쓴다(`planner: rule`과 짝 비교용) |
| `LfPose` | `x, y, yaw, travel, pitch_f, rocking` | 좌표 변환, 언덕·흔들림 감속 |
| `/odom` | pose, twist | 내부 자세, 현재 속도 |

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
   - 끝점: 사용 점이 끝나는 곳에서 `v_end` = v_min('open'·'len'), 결승 T면 0.
   - `v_env = min_i sqrt(v_c(i)² + 2·a_dec·max(0, sᵢ − brake_margin))` (sᵢ: 로봇에서 경로를 따라 잰 거리)
   - 결과: 확인된 직선이 길면 `v_straight`까지 올라가고, 커브·시야 끝 앞에서 미리 줄인다. 시야가 약 0.45 m라 a_dec 0.3이면 직선 상한은 약 0.52 m/s, a_dec 0.5면 약 0.67 m/s다.
2. **꼭짓점(급커브):** 앞 `corner_brake_reach` 안에서 `corner_win` 안에 방향이 `corner_turn_deg` 이상 꺾이는 점(Python `rule.find_vertex`와 같은 규칙)을 찾는다. `v ≤ sqrt(corner_approach_v² + 2·a_dec·max(0, d_v − corner_slow_dist))`
3. **판단 상한:** `use_planner_limit`가 참이면 `v ≤ speed_limit`(마지막으로 받은 값).
4. **기억 구간:** 제동 거리 안에 기억·연결 점(confidence < 0.99)이 있으면 `v ≤ v_memory`.
5. **상태 상한:** 5장(HOLD, PREDICT).
6. **선회 중:** `v ≤ a_lat / |ω_prev|`(ω_prev > 0.1일 때).
7. **언덕·흔들림:** `|pitch_f| > 3°`면 `v ≤ v_hill`. `rocking`이고 `rock_v_cap > 0`이면 `v ≤ rock_v_cap`(Python과 같음).

## 7. 조향

Python `RuleController`(corner_ld 켬)와 같은 규칙을 옮긴다.

- 미리보기 거리 `ld = lookahead_min + lookahead_gain · v`. 꼭짓점이 그 안에 있으면 `ld = max(corner_ld_min, d_v)`(꼭짓점을 질러가지 않는다).
- 목표점: 경로에서 로봇과의 거리가 처음으로 ld 이상인 점. 없으면 마지막 점.
- `|α| > spin_alpha_deg`(60°)면 제자리 선회 시작(v = `corner_pivot_v`, ω = clamp(`spin_gain`·α, ±`corner_pivot_w`)). `|α| < corner_align_deg`(20°)가 될 때까지 유지한다(히스테리시스).
- 그 밖에는 `ω = 2·v·y / d²`.
- ω는 ±`omega_max`로 자른다.

## 8. 시작 · 결승 · 탐색

- **시작:** launch의 20초 지연(R3)은 그대로다. 노드 안에서 첫 `/odom` 뒤 `start_hold_s` 동안 0을 낸다.
- **결승:** `t_point`를 로봇 기준으로 옮겨 `x < 0.01`이고 거리 < `finish_radius`(0.15)면 DONE이다. `reached finish, stopping (driven X m)` 로그를 남기고 이후 0만 낸다.
- **탐색(LOST):** 먼저 정지한다. 그다음 마지막으로 돌던 쪽(|ω| > 0.05였던 부호, 없으면 마지막 경로 끝 곡률의 부호, 그것도 없으면 왼쪽)으로 `search_w`(0.8 rad/s) 제자리 회전한다. `search_creep` > 0이면 그 거리만큼 먼저 v_min으로 직진한다.
- **종료:** 노드가 내려갈 때 0 Twist를 한 번 낸다.

## 9. Python 쪽 변경 (공용 파일, 팀 알림)

| 파일 | 변경 |
|---|---|
| `node_core.py` | 파라미터 `control_external`(bool, 기본 false) 선언. `ControlLoop.control()`은 external이면 `prune()`만 하고 돌아간다 |
| `follower_node.py` | external이면: `/cmd_vel` 구독 → `v_cmd`, `w_cmd`. on_odom 뒤 `/lf/pose` 발행(분리 모드 `perception_node`와 같은 내용). replan 뒤 `/lf/path` 발행(`split/codec.make_path` 재사용). 종료 시 0 Twist를 내지 않음 |
| `launch/line_follower.launch.py`, `robot.launch.py`, `split.launch.py` | 인자 `control:=python|cpp`(기본 python). cpp면 C++ 노드를 같은 지연으로 띄우고 `control_external: true`를 넘긴다. 분리 모드는 Python `control_node` 대신 C++ 노드 |
| `package.xml` (line_follower) | `exec_depend line_follower_control` |
| `config/local_cpp.yaml` (새 파일) | 오버레이: `follower_node: planner: judge, control_external: true, v_max: 0.6` + `local_path_controller:` 파라미터 |
| `src/line_follower/Dockerfile.submission` | `src/line_follower_interfaces`, `src/line_follower_control`도 COPY하고 빌드 |

## 10. C++ 패키지 (`line_follower_control`)

| 파일 | 내용 |
|---|---|
| `include/line_follower_control/local/geometry.hpp` | Pose2, 변환, 다시 뽑기, 곡률, 꼭짓점 찾기 |
| `include/.../local/path_buffer.hpp` + `src/local/path_buffer.cpp` | 자세 기록(O), T_PO, LocalPath·LinePath 고정, prune, 앞쪽 사용·예측 길이 |
| `include/.../local/speed_planner.hpp` + `.cpp` | 6장 |
| `include/.../local/tracker.hpp` + `.cpp` | 5·7·8장. 입력: 버퍼, 시각, 자세 정보. 출력: (v, ω, 상태, 디버그 값) |
| `src/local_path_controller_node.cpp` | 구독·발행, 파라미터, 100 Hz 타이머, 틱 주기 p50/p95 10 s마다 로그, 멈춤 주입 |
| `test/test_local_*.cpp` | gtest |
| `CMakeLists.txt`, `package.xml` | `local_control` 라이브러리, 실행 파일 `local_path_controller`, `std_msgs` 의존 추가 |

핵심 라이브러리는 ROS 헤더를 쓰지 않는다(시각은 double 초, 점은 구조체). 노드만 rclcpp를 안다.

## 11. 파라미터 (`local_path_controller`, 기본값)

| 이름 | 기본 | 뜻 |
|---|---|---|
| `control_rate_hz` | 100 | 제어 주기 |
| `v_straight`, `v_min` | 0.6, 0.06 | 최고 / 최저 속도 [m/s] |
| `a_acc`, `a_dec`, `a_brake` | 0.6, 0.3, 0.8 | 가속 / 포락선 감속 / 틱당 최대 감속 [m/s²] |
| `a_lat` | 0.25 | 횡가속 [m/s²] |
| `brake_margin` | 0.10 | 포락선 여유 [m] |
| `omega_max` | 3.0 | [rad/s] (Python과 같음) |
| `lookahead_min`, `lookahead_gain` | 0.10, 0.30 | |
| `corner_turn_deg`, `corner_win`, `corner_brake_reach` | 50, 0.06, 0.6 | 꼭짓점 |
| `corner_approach_v`, `corner_slow_dist`, `corner_ld_min` | 0.06, 0.12, 0.03 | |
| `spin_alpha_deg`, `corner_align_deg`, `spin_gain`, `corner_pivot_w`, `corner_pivot_v` | 60, 20, 2.5, 1.0, 0.0 | 선회 |
| `conf_usable` | 0.5 | 사용 점 신뢰도 하한 |
| `v_memory`, `v_predict`, `predict_max_dist` | 0.18, 0.10, 0.45 | |
| `t_stale`, `t_lost` | 0.15, 1.0 | 멈춤 판정 [s] |
| `min_usable_len` | 0.05 | [m] |
| `use_planner_limit` | true | |
| `v_hill`, `rock_v_cap` | 0.30, 0.0 | |
| `start_hold_s`, `finish_radius` | 0.0, 0.15 | |
| `search_w`, `search_creep` | 0.8, 0.0 | |
| `test_drop_period_s`, `test_drop_len_s` | 0, 0 | 멈춤 주입(시험 전용): 주기마다 길이만큼 `/lf/local_path`, `/lf/path`, `/lf/pose`를 버린다 |

## 12. 시험

**단위(gtest, 먼저 작성):**
- path_buffer: 0.2 s 늦은 LocalPath가 그 시각 자세로 O에 정확히 고정(오차 < 1 mm). T_PO로 t_point 변환. prune. 사용·예측 길이.
- speed_planner: 0.45 m 직선 'open' → `sqrt(v_min² + 2·0.3·0.35)` ±1 %. 0.8 m 직선 'len' → v_straight. 0.3 m 앞 직각 꼭짓점 → 꼭짓점에서 ≤ corner_approach_v가 되도록 감속. 원호 r 0.22 → sqrt(0.25·0.22). 판단 상한 적용. 가속·감속 제한.
- tracker: 가짜 시계로 WAIT→TRACK→HOLD→LOST, TRACK→PREDICT→LOST, 복귀. HOLD 감속 곡선. 선회 히스테리시스. 결승 정지. 탐색 방향.

**Python(pytest):** `control_external`이면 `/cmd_vel`을 내지 않고, `/lf/path`·`/lf/pose`를 내며, 받은 `/cmd_vel`로 `v_cmd`가 바뀌고, `prune()`은 계속 돈다. external false면 지금과 같다.

**ROS 왕복:** C++ 노드에 합성 `/odom` + `/lf/local_path`를 주면 0이 아닌 `/cmd_vel`. 입력을 끊으면 `t_lost` 안에 0으로 떨어진다.

**Gazebo bench (R8: 튜닝 맵으로 비교, 공식 트랙은 최종 확인만):**
- 프로파일: `pkg_judge_py`(judge + Python rule, 기준) vs `pkg_judge_cpp`(judge + C++).
- 튜닝 비교: official_like50 · tiles60 · decoy1000_train에서 고른 맵, 짝 비교 10회 이상, Fisher p. corner4 / irregular(판단 팀 튜닝 맵)도 본다.
- 멈춤 주입: 같은 맵에서 C++ `test_drop 3 s / 0.3 s` vs 주입 없음.
- 틱 주기: C++ 노드 p50/p95, 기준(Python 제어 틱) p50/p95.
- 최종 확인(설정 확정 후 1회): 공식 트랙 ×10.

**성공 기준:**
1. 튜닝 맵 완주율이 기준보다 나쁘지 않고(Fisher로 유의하게 나쁘지 않음), 평균 진행 속도는 기준보다 빠르다.
2. 멈춤 주입 완주율 ≥ 주입 없음의 90 %.
3. C++ 틱 주기 p95 ≤ 12 ms.
4. 최종 확인: 공식 트랙 ≥ 9/10, 랩 시간 < 기준(judge + Python 62.7 s, 2026-12-01 README).
5. CI 5단계 로컬 통과(R9). 제출 Dockerfile 빌드 통과.

## 13. 팀에 알릴 것

- **공용 파일 변경:** `follower_node.py`, `node_core.py`, launch, `package.xml`, `Dockerfile.submission`(9장). 기본 동작(`control:=python`)은 그대로다.
- **판단 팀 요청(이번 작업 밖):**
  1. 점마다 목표 속도나 코너까지 거리(NOTES 5장 제안)가 오면 제어의 꼭짓점 탐색을 대신할 수 있다.
  2. `valid_until`, `capture_stamp`를 채워 주면 나이 계산이 정확해진다.
  3. `speed_limit`이 노드 `v_max`를 상한으로 쓴다. C++ 모드는 오버레이로 0.6을 준다.

## 14. 위험

| 위험 | 대응 |
|---|---|
| `follower_node: v_max: 0.6`이 판단의 다른 동작을 바꿀 수 있음 | 확인함(2026-12-02): 제어 플러그인 밖에서 `v_max`는 judge의 `speed_limit` 계산(`judge.py:163`)에만 쓰인다. external 모드에서는 Python 제어가 돌지 않으므로 영향은 `speed_limit`뿐이다 |
| `/lf/pose`(P)와 원시 `/odom`(O)의 미끄러짐 차이 | T_PO를 `/lf/pose`마다 갱신하므로 짧은 구간의 상대 이동만 O에 의존한다 |
| 제자리 선회 중 오도메트리 미끄러짐 | Python과 같은 선회 속도 상한(`corner_pivot_w` 1.0) |
| 시야 거리 때문에 직선 고속 이득이 작을 수 있음 | `a_dec`를 튜닝 맵에서 함께 튜닝한다. 이득이 없으면 v_straight를 낮춘다 |
| 제출 Dockerfile 변경 | CI의 competition build와 `Dockerfile.submission` 빌드를 둘 다 확인한다 |
