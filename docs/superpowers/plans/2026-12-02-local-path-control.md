# C++ local path controller Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 판단(judge)의 `/lf/local_path`를 받아 주행하는 C++ 제어 노드 `local_path_controller`를 만들고, 단일 노드·분리 모드 모두에서 `control:=cpp`로 쓸 수 있게 한다(멈춤 대응, 직선 고속, 급커브 확실 감속).

**Architecture:** ROS를 모르는 C++ 핵심 라이브러리(`local_control`: geometry, path_buffer, speed_planner, tracker)와 이를 감싼 rclcpp 노드(`local_path_controller`, 100 Hz)를 기존 C++ 패키지 `line_follower_control`에 둔다. 노드의 내부 좌표계 O는 `/imu` 방향 + `/odom` 전진 속도 적분이다(Gazebo에서 바퀴가 미끄러져 `/odom` 방향이 틀린다, spec 1.2). 조향에는 각속도 제한(`yaw_acc_max`)이 있다. Python `follower_node`는 `control_external: true`일 때 `/cmd_vel`을 내지 않고 `/lf/pose`, `/lf/path`를 낸다. launch 인자 `control:=python|cpp`(기본 python)로 고른다. 튜닝은 개발용 완벽 경로 oracle(`experiments/oracle/run_oracle_local.py`)로 먼저 하고 judge 경로로 확인한다.

**Tech Stack:** ROS 2 Jazzy, rclcpp, C++17, ament_cmake + gtest, Python 3 (rclpy, pytest), Gazebo Harmonic bench (`experiments/bench.py`).

**Spec:** `docs/superpowers/specs/2026-12-02-local-path-control-design.md` (이 계획은 spec을 근거로 한다. 실행자는 둘 다 읽는다)

## Global Constraints

- 판단 코드(`src/line_follower/line_follower/planning/`)는 고치지 않는다(main 우선).
- 기본 동작은 그대로다: launch 기본 `control:=python`, `config/rule.yaml` 변경 없음.
- 로봇 런타임 토픽은 `/camera/image_raw`, `/imu`, `/odom`, `/cmd_vel`과 내부 `/lf/*`만 쓴다(R1). 정답(GT)은 평가·렌더 도구와 개발용 oracle(`experiments/oracle/`, 제출물에 들어가지 않음)에서만 쓴다.
- 20초 출발 지연(R3)은 launch가 그대로 지킨다.
- 비교·튜닝은 튜닝 맵으로 한다(R8). 주 비교는 decoy1000 학습 맵 12개(`decoy_0003 0039 0042 0052 0067 0069 0091 0120 0128 0137 0145 0149`, 목록 `experiments/control/decoy12.txt`, Task 8)에서 먼저 완벽 경로 oracle(ORACLE_LEVEL=1), 다음 judge 경로로 한다. official_like50, irregular, corner_repeat는 스모크·멈춤 주입·참고용이다. 공식 트랙, 평가 seed 0–39, decoy 시험 맵 950–999는 최종 확인(Task 9)에만 쓴다.
- 튜닝 맵의 Python 기준은 `speed_profile: []`로 돌린다(`rule.yaml`의 거리 표는 공식 트랙 전용, spec 1.2). ROS 인자로는 빈 배열의 타입을 정할 수 없으므로 노드 기본값과 같은 `-p speed_profile:=[0.0]`(3개 묶음 0개 = 표 없음)을 준다. 공식 트랙 최종 확인의 Python 기준은 `rule.yaml` 그대로다.
- bench `--jobs`는 컨테이너당 7 이하다(`experiments/control/bench.sh`가 검사한다).
- PR 전 CI 5단계 로컬 통과(R9). 큰 데이터(bench 출력 `out/`, `eval_out/`, 생성 맵)는 커밋하지 않는다(R10): 커밋은 항상 파일 경로를 지정해서 한다(`git add -A` 금지).
- C++17, `-Wall -Wextra -Wpedantic` 경고 없이 빌드. 핵심 라이브러리는 ROS 헤더를 포함하지 않는다.
- `local_path_controller`의 모든 파라미터는 double(또는 bool)이고 yaml에는 소수점 값으로 적는다(`100.0`, `1.0`).
- 커밋 메시지: 영어 한 줄 요약 + 필요하면 본문, 마지막 줄 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- push / PR은 사용자에게 묻고 나서만 한다.
- 작업 위치: worktree `/home/sion/Line_Tracer /eval/wt/local-cpp`(브랜치 `control/local-cpp`), 랩 컨테이너 `lf_c`(ROS 도메인 70–89). 경로에 공백이 있으니 항상 따옴표로 감싼다.

## 공통 명령 (모든 Task에서 사용)

```bash
cd "/home/sion/Line_Tracer /eval/wt/local-cpp"
export LAB_NAME=lf_c
tools/lab_env.sh up                        # 컨테이너가 없으면 만든다 (worktree를 /ws로 마운트)
lab() { docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; [ -f /ws/install_lab/setup.bash ] && source /ws/install_lab/setup.bash; cd /ws && $1"; }
CB='colcon --log-base log_lab build --build-base build_lab --install-base install_lab --cmake-args -DCMAKE_BUILD_TYPE=Release'
CT='colcon --log-base log_lab test --build-base build_lab --install-base install_lab'
CR='colcon test-result --test-result-base build_lab --verbose'
```

## File Structure

| 파일 | 책임 |
|---|---|
| `src/line_follower_control/include/line_follower_control/local/geometry.hpp`, `src/local/geometry.cpp` | Pt / Pose2, 좌표 변환, 다시 뽑기, 곡률, 꼭짓점 찾기 |
| `.../local/path_buffer.hpp`, `src/local/path_buffer.cpp` | 내부 좌표계 O 자세 계산(`DeadReckoner`: `/imu` 방향 + `/odom` 전진 속도)과 기록(`PoseHistory`), Python 좌표계 앵커, LocalPath·LinePath를 O에 고정, prune |
| `.../local/speed_planner.hpp`, `src/local/speed_planner.cpp` | 제동 포락선, 꼭짓점 접근 속도, 판단 상한 |
| `.../local/tracker.hpp`, `src/local/tracker.cpp` | 상태 머신(WAIT/TRACK/HOLD/PREDICT/LOST/DONE), 가감속, pure pursuit + 선회, 각속도 제한(`yaw_acc_max`), 코너 미리보기 줄이기(`corner_ld_shrink`, 기본 끔), 결승, 탐색 |
| `.../local/local_path_controller_node.hpp`, `src/local/local_path_controller_node.cpp` | rclcpp 노드: 구독(`/odom`, `/imu`, `/lf/*`)·발행·파라미터·타이머·멈춤 주입·틱 주기 로그 |
| `src/line_follower_control/src/local_path_controller_main.cpp` | `main()` + 종료 직전 0 Twist |
| `src/line_follower_control/test/test_local_*.cpp` | gtest 5개 |
| `src/line_follower/line_follower/external_control.py` | Python 쪽 `/lf/pose`·`/lf/path` 발행, `/cmd_vel` 구독 |
| `src/line_follower/line_follower/node_core.py`, `follower_node.py` | `control_external` 파라미터와 연결 |
| `src/line_follower/test/test_external_control.py` | pytest |
| `src/line_follower/config/local_cpp.yaml` | C++ 모드 오버레이 |
| `src/line_follower/launch/{line_follower,split,robot}.launch.py` | `control:=cpp` |
| `src/line_follower/package.xml`, `src/line_follower/Dockerfile.submission` | 제출 구성 |
| `src/line_follower_tests/test/test_static_policy.py` | `/cmd_vel` C++ 발행 허용 목록 |
| `experiments/user_base/cpp_control.py`, `test_cpp_control.py` | bench: `control_external`이면 C++ 노드를 같이 띄우고 끄기(run_user.py와 run_oracle_local.py가 같이 씀) |
| `experiments/user_base/run_user.py` | bench: C++ 노드 같이 띄우기(`cpp_control.py`) |
| `experiments/oracle/run_oracle_local.py` | 개발 전용(제출 제외, 정답을 읽음): oracle 경로로 judge의 `/lf/local_path`를 내서 C++ 노드를 완벽 경로로 튜닝 |
| `experiments/control/bench.sh`, `compare.py`, `test_compare.py`, `render_compare.py`, `decoy12.txt`, `README.md` | 비교 실험 도구(McNemar, Fisher, Wilcoxon), 튜닝 맵 목록, 결과 기록 |

---

### Task 1: 작업 환경 + geometry

**Files:**
- Create: `src/line_follower_control/include/line_follower_control/local/geometry.hpp`
- Create: `src/line_follower_control/src/local/geometry.cpp`
- Create: `src/line_follower_control/test/test_local_geometry.cpp`
- Modify: `src/line_follower_control/CMakeLists.txt`

**Interfaces:**
- Produces (namespace `line_follower_control::local`): `struct Pt {double x, y;}`, `struct Pose2 {double x, y, yaw;}`, `double wrap(double)`, `Pt to_world(const Pose2&, const Pt&)`, `Pt to_local(const Pose2&, const Pt&)`, `Pose2 compose(const Pose2&, const Pose2&)`, `Pose2 inverse(const Pose2&)`, `double norm(const Pt&)`, `std::vector<double> arc_lengths(const std::vector<Pt>&)`, `std::vector<Pt> resample(const std::vector<Pt>&, double step)`, `std::vector<double> curvature(const std::vector<Pt>& q, double step, int half = 2)`, `struct Vertex {std::size_t index; Pt p; double turn;}`, `std::optional<Vertex> find_vertex(const std::vector<Pt>& rp, double reach, double win, double turn_deg)`. CMake 라이브러리 이름 `local_control`.

- [ ] **Step 1: 컨테이너를 띄우고 기준선 빌드·시험 결과를 남긴다**

```bash
cd "/home/sion/Line_Tracer /eval/wt/local-cpp"; export LAB_NAME=lf_c; tools/lab_env.sh up
lab "$CB" 2>&1 | tail -3
lab "export ROS_DOMAIN_ID=78; $CT --ctest-args -E 'test_pipeline_launch|test_gcs_launch|test_component_launch'; $CR" 2>&1 | tail -5 | tee /tmp/claude-1000/baseline_tests.txt
```
Expected: 빌드 성공. 시험 요약 한 줄(예: `Summary: N tests, F errors, E failures, S skipped`)을 기록해 둔다(이후 Task에서 "새로 깨진 것 없음" 비교 기준).

- [ ] **Step 2: 실패하는 시험 작성** — `src/line_follower_control/test/test_local_geometry.cpp`

```cpp
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "line_follower_control/local/geometry.hpp"

using namespace line_follower_control::local;

namespace
{
std::vector<Pt> straight(double x0, double len, double step = 0.02)
{
  std::vector<Pt> p;
  const int n = static_cast<int>(std::round(len / step));
  for (int i = 0; i <= n; ++i) {p.push_back({x0 + i * step, 0.0});}
  return p;
}
// straight a metres, a vertex turning deg, then straight b metres (2 cm points)
std::vector<Pt> corner(double a, double deg, double b, double step = 0.02)
{
  std::vector<Pt> p = straight(0.0, a, step);
  const double h = deg * M_PI / 180.0;
  const int n = static_cast<int>(std::round(b / step));
  for (int i = 1; i <= n; ++i) {p.push_back({a + i * step * std::cos(h), i * step * std::sin(h)});}
  return p;
}
std::vector<Pt> arc(double r, double len, double step = 0.02)
{
  std::vector<Pt> p;
  const int n = static_cast<int>(std::round(len / step));
  for (int i = 0; i <= n; ++i) {
    const double th = i * step / r;
    p.push_back({r * std::sin(th), r * (1.0 - std::cos(th))});
  }
  return p;
}
double max_of(const std::vector<double> & v)
{
  double m = 0.0;
  for (double x : v) {m = std::max(m, x);}
  return m;
}
}  // namespace

TEST(LocalGeometry, FramesRoundTrip)
{
  const Pose2 pose{1.0, 2.0, M_PI / 2};
  const Pt w = to_world(pose, {0.5, 0.0});
  EXPECT_NEAR(w.x, 1.0, 1e-12);
  EXPECT_NEAR(w.y, 2.5, 1e-12);
  const Pt l = to_local(pose, w);
  EXPECT_NEAR(l.x, 0.5, 1e-12);
  EXPECT_NEAR(l.y, 0.0, 1e-12);
  const Pose2 id = compose(pose, inverse(pose));
  EXPECT_NEAR(id.x, 0.0, 1e-12);
  EXPECT_NEAR(id.y, 0.0, 1e-12);
  EXPECT_NEAR(id.yaw, 0.0, 1e-12);
}

TEST(LocalGeometry, WrapKeepsAnglesWithinPi)
{
  EXPECT_NEAR(wrap(3.0 * M_PI / 2), -M_PI / 2, 1e-12);
  EXPECT_NEAR(wrap(-3.0 * M_PI / 2), M_PI / 2, 1e-12);
}

TEST(LocalGeometry, ResampleKeepsSpacing)
{
  const auto q = resample(straight(0.0, 0.44), 0.03);
  ASSERT_EQ(q.size(), 15u);          // 0, 0.03, ..., 0.42
  EXPECT_NEAR(q[1].x, 0.03, 1e-9);
  EXPECT_NEAR(q.back().x, 0.42, 1e-9);
}

TEST(LocalGeometry, CurvatureOfArcCornerAndStraight)
{
  EXPECT_NEAR(max_of(curvature(resample(arc(0.22, 0.45), 0.03), 0.03)), 1.0 / 0.22, 0.1);
  // a right angle reads 13.09 1/m, the same as planning/local_path.max_curvature
  EXPECT_NEAR(max_of(curvature(resample(corner(0.30, 90.0, 0.30), 0.03), 0.03)), (M_PI / 2) / 0.12, 0.1);
  EXPECT_NEAR(max_of(curvature(resample(straight(0.0, 0.45), 0.03), 0.03)), 0.0, 1e-9);
}

TEST(LocalGeometry, FindVertexOnSharpCornersOnly)
{
  const auto v = find_vertex(corner(0.30, 90.0, 0.30), 0.6, 0.06, 50.0);
  ASSERT_TRUE(v.has_value());
  EXPECT_NEAR(v->p.x, 0.30, 0.021);
  EXPECT_NEAR(v->p.y, 0.0, 0.021);
  EXPECT_NEAR(v->turn, M_PI / 2, 0.05);
  EXPECT_FALSE(find_vertex(arc(0.22, 0.45), 0.6, 0.06, 50.0).has_value());
  EXPECT_FALSE(find_vertex(corner(0.30, 90.0, 0.30), 0.2, 0.06, 50.0).has_value());   // beyond reach
}
```

`CMakeLists.txt`의 `if(BUILD_TESTING)` 블록 안, 기존 `test_safety_policy` 아래에 추가:

```cmake
  ament_add_gtest(test_local_geometry test/test_local_geometry.cpp)
  target_link_libraries(test_local_geometry local_control)
```

- [ ] **Step 3: 시험이 실패하는지 확인**

Run: `lab "$CB --packages-select line_follower_control" 2>&1 | tail -5`
Expected: FAIL — CMake가 `local_control` 타깃을 모르거나 `geometry.hpp`를 찾지 못한다.

- [ ] **Step 4: 구현** — `include/line_follower_control/local/geometry.hpp`

```cpp
#pragma once

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

namespace line_follower_control::local
{
struct Pt
{
  double x{0.0};
  double y{0.0};
};

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

double wrap(double a);
Pt to_world(const Pose2 & pose, const Pt & p);      // p in the frame of `pose` -> world
Pt to_local(const Pose2 & pose, const Pt & p);      // world -> the frame of `pose`
Pose2 compose(const Pose2 & a, const Pose2 & b);    // a o b (b given in a's frame)
Pose2 inverse(const Pose2 & a);
double norm(const Pt & p);

// Cumulative arc length along p (same size as p, starts at 0).
std::vector<double> arc_lengths(const std::vector<Pt> & p);
// Points every `step` metres of arc length along p, from p[0] (included) to its end.
std::vector<Pt> resample(const std::vector<Pt> & p, double step);
// |curvature| at each resampled point (spacing `step`): heading change between segments
// i - half and i + half over 2 * half * step, as planning/local_path.max_curvature. 0 near the ends.
std::vector<double> curvature(const std::vector<Pt> & q, double step, int half = 2);

struct Vertex
{
  std::size_t index;
  Pt p;
  double turn;      // + = left [rad]
};
// Nearest sharp corner ahead (robot frame): the heading turns >= turn_deg within win metres;
// only points with x > 0 within path length `reach` count (control/rule.py find_vertex).
std::optional<Vertex> find_vertex(const std::vector<Pt> & rp, double reach, double win, double turn_deg);
}  // namespace line_follower_control::local
```

`src/local/geometry.cpp`

```cpp
#include "line_follower_control/local/geometry.hpp"

#include <algorithm>

namespace line_follower_control::local
{
double wrap(double a) {return std::remainder(a, 2.0 * M_PI);}

Pt to_world(const Pose2 & pose, const Pt & p)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  return {pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y};
}

Pt to_local(const Pose2 & pose, const Pt & p)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double dx = p.x - pose.x, dy = p.y - pose.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const Pt p = to_world(a, {b.x, b.y});
  return {p.x, p.y, wrap(a.yaw + b.yaw)};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {-(c * a.x + s * a.y), -(-s * a.x + c * a.y), wrap(-a.yaw)};
}

double norm(const Pt & p) {return std::hypot(p.x, p.y);}

std::vector<double> arc_lengths(const std::vector<Pt> & p)
{
  std::vector<double> s(p.size(), 0.0);
  for (std::size_t i = 1; i < p.size(); ++i) {
    s[i] = s[i - 1] + std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
  }
  return s;
}

std::vector<Pt> resample(const std::vector<Pt> & p, double step)
{
  if (p.size() < 2 || step <= 0.0) {return p;}
  const auto s = arc_lengths(p);
  const auto n = static_cast<std::size_t>(std::floor(s.back() / step + 1e-9));
  std::vector<Pt> q;
  q.reserve(n + 1);
  std::size_t k = 0;
  for (std::size_t i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) * step;
    while (k + 2 < p.size() && s[k + 1] < t) {++k;}
    const double seg = s[k + 1] - s[k];
    const double u = seg > 1e-12 ? std::clamp((t - s[k]) / seg, 0.0, 1.0) : 0.0;
    q.push_back({p[k].x + u * (p[k + 1].x - p[k].x), p[k].y + u * (p[k + 1].y - p[k].y)});
  }
  return q;
}

std::vector<double> curvature(const std::vector<Pt> & q, double step, int half)
{
  std::vector<double> k(q.size(), 0.0);
  if (q.size() < 2 || half < 1) {return k;}
  std::vector<double> h(q.size() - 1);
  for (std::size_t i = 0; i + 1 < q.size(); ++i) {
    h[i] = std::atan2(q[i + 1].y - q[i].y, q[i + 1].x - q[i].x);
  }
  const auto hh = static_cast<std::size_t>(half);
  for (std::size_t i = hh; i + hh < h.size(); ++i) {
    k[i] = std::abs(wrap(h[i + hh] - h[i - hh])) / (2.0 * half * step);
  }
  return k;
}

std::optional<Vertex> find_vertex(const std::vector<Pt> & rp, double reach, double win, double turn_deg)
{
  if (rp.size() < 3) {return std::nullopt;}
  std::vector<double> s{0.0}, h;
  std::vector<std::size_t> idx;
  for (std::size_t k = 1; k < rp.size(); ++k) {
    const double dx = rp[k].x - rp[k - 1].x, dy = rp[k].y - rp[k - 1].y;
    const double seg = std::hypot(dx, dy);
    if (seg < 1e-4) {continue;}
    s.push_back(s.back() + seg);
    h.push_back(std::atan2(dy, dx));
    idx.push_back(k);
  }
  const double thr = turn_deg * M_PI / 180.0;
  for (std::size_t a = 0; a < h.size(); ++a) {
    if (s[a] > reach) {break;}
    std::size_t b = a;
    while (b + 1 < h.size() && s[b + 1] - s[a] <= win) {++b;}
    if (b > a && std::abs(wrap(h[b] - h[a])) >= thr) {
      std::size_t best = a + 1;           // the point with the largest single heading step
      for (std::size_t j = a + 1; j <= b; ++j) {
        if (std::abs(wrap(h[j] - h[j - 1])) > std::abs(wrap(h[best] - h[best - 1]))) {best = j;}
      }
      const std::size_t i = idx[best - 1];
      if (rp[i].x > 0.0) {return Vertex{i, rp[i], wrap(h[b] - h[a])};}
    }
  }
  return std::nullopt;
}
}  // namespace line_follower_control::local
```

`CMakeLists.txt`: `add_library(control_core ...)` 블록 아래에 추가

```cmake
# local path controller core (docs/superpowers/specs/2026-12-02-local-path-control-design.md): no ROS headers
add_library(local_control
  src/local/geometry.cpp)
target_include_directories(local_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(local_control PUBLIC cxx_std_17)
```
그리고 `install(TARGETS control_core ...)`를 `install(TARGETS control_core local_control ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)`로 바꾼다.

- [ ] **Step 5: 시험 통과 확인**

Run: `lab "$CB --packages-select line_follower_control && export ROS_DOMAIN_ID=78 && $CT --packages-select line_follower_control --ctest-args -R test_local && $CR" 2>&1 | tail -8`
Expected: `test_local_geometry` 5개 PASS, 경고 없음.

- [ ] **Step 6: Commit**

```bash
git add src/line_follower_control/CMakeLists.txt src/line_follower_control/include/line_follower_control/local/geometry.hpp \
        src/line_follower_control/src/local/geometry.cpp src/line_follower_control/test/test_local_geometry.cpp
git commit -m "control: local path controller geometry (frames, resample, curvature, vertex)" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 2: DeadReckoner + PoseHistory + PathBuffer

내부 좌표계 O(spec 3.1)는 원시 `/odom`이 아니다. 방향은 `/imu` orientation의 yaw(Python `node_core.on_imu`와 같은 식), 위치는 `/odom` 메시지마다 `twist.linear.x`를 그 방향으로 적분한다(dt는 `/odom` stamp 차이, 첫 메시지가 원점을 odom (x, y)에 둔다). 근거: Gazebo에서 바퀴가 미끄러져 좌우 회전 몇 번 뒤 `/odom` yaw는 0.0°인데 실제 yaw는 79.8° 돌아 있었다(spec 1.2). 첫 `/imu` 전에는 `/odom` yaw로 대신한다. IMU가 `/odom`보다 늦게 시작하면 그 순간의 차이를 상수로 더해 O가 끊기지 않게 한다(보통은 IMU가 먼저 와서 0). 적분 방향은 직전·현재 방향의 중간값이다(`node_core.on_odom`과 같음). 시계가 뒤로 가면(시뮬레이터 리셋) 원점을 다시 잡는다. 주행 중 `/imu`가 끊기면(`/odom` 갱신 때 최신 IMU 표본의 stamp가 0.5 s보다 오래됨) 마지막 방향에서 `/odom` `twist.angular.z`를 적분해 방향을 잇고, IMU가 돌아오면 그 순간의 차이를 새 상수로 잡아 IMU 방향으로 돌아간다(O는 끊기지 않음). `PoseHistory`와 T_PO 계산은 그대로이고, 원시 odom 자세 대신 이 O 자세를 받는다. 외삽은 odom 전진 속도와 IMU `angular_velocity.z`(IMU가 끊긴 동안은 odom `angular.z`)로 한다.

**Files:**
- Create: `src/line_follower_control/include/line_follower_control/local/path_buffer.hpp`
- Create: `src/line_follower_control/src/local/path_buffer.cpp`
- Create: `src/line_follower_control/test/test_local_path_buffer.cpp`
- Modify: `src/line_follower_control/CMakeLists.txt` (`local_control`에 소스 추가, 시험 추가)

**Interfaces:**
- Consumes: Task 1의 `Pt`, `Pose2`, `wrap`, `to_world`, `compose`, `inverse`.
- Produces: `class DeadReckoner {explicit DeadReckoner(double imu_timeout_s = 0.5); void on_imu(double t, double yaw, double w); Pose2 on_odom(double t, double x, double y, double odom_yaw, double v, double odom_w); bool started(); bool imu_seen(); bool imu_stale(); Pose2 pose(); double yaw_rate();}`(`on_imu`의 `t`: `/imu` header.stamp. `imu_stale()`: `/odom` 갱신 때 최신 IMU 표본이 `imu_timeout_s`보다 오래되어 방향을 odom `angular.z`로 적분하는 중, 다음 IMU 표본까지. `yaw_rate()`: IMU가 왔고 끊기지 않았으면 IMU `angular_velocity.z`, 아니면 odom `angular.z`), `enum class EndState {Open, T, Len}`, `EndState end_state_from(const std::string&)`, `struct PathPoint {Pt p; double conf;}`, `class PoseHistory {add(double t, const Pose2&, double v, double w); bool empty(); Pose2 latest(); Pose2 at(double t, double max_extra = 0.1);}`, `class PathBuffer {set_anchor(const Pose2& p_pose, const Pose2& o_pose); bool has_anchor(); Pt p_to_o(const Pt&); set_local(double stamp, const Pose2& o_at_stamp, const std::vector<PathPoint>& robot_pts, double speed_limit); set_line_path(double stamp, const std::vector<Pt>& p_pts, EndState, std::optional<Pt> t_point_p); prune(const Pt& robot); bool has_path(); bool local_seen(); double stamp(); double speed_limit(); EndState end(); std::optional<Pt> t_point(); const std::vector<PathPoint>& points();}`.

- [ ] **Step 1: 실패하는 시험 작성** — `test/test_local_path_buffer.cpp`

```cpp
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "line_follower_control/local/path_buffer.hpp"

using namespace line_follower_control::local;

TEST(DeadReckoner, HeadingFromTheImuPositionFromOdomSpeed)
{
  DeadReckoner d;
  d.on_imu(10.0, M_PI / 2, 0.0);
  Pose2 p = d.on_odom(10.0, 1.0, 2.0, 0.0, 0.2, 0.0);      // the first message sets the origin
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 2.0, 1e-12);
  EXPECT_NEAR(p.yaw, M_PI / 2, 1e-12);
  for (int i = 1; i <= 10; ++i) {
    d.on_imu(10.0 + 0.1 * i, M_PI / 2, 0.0);
    p = d.on_odom(10.0 + 0.1 * i, 5.0, 5.0, 0.3 * i, 0.2, 1.0);   // slipping odom pose / yaw: unused
  }
  EXPECT_NEAR(p.x, 1.0, 1e-9);
  EXPECT_NEAR(p.y, 2.2, 1e-9);                             // 0.2 m/s for 1 s along the IMU heading
  EXPECT_NEAR(p.yaw, M_PI / 2, 1e-12);
  EXPECT_NEAR(d.yaw_rate(), 0.0, 1e-12);                   // IMU angular_velocity.z, not odom's 1.0
}

TEST(DeadReckoner, OdomYawUntilTheFirstImuThenNoJump)
{
  DeadReckoner d;
  Pose2 p = d.on_odom(0.0, 0.0, 0.0, 0.5, 0.0, 0.0);
  EXPECT_FALSE(d.imu_seen());
  EXPECT_NEAR(p.yaw, 0.5, 1e-12);                          // no IMU yet: /odom yaw
  p = d.on_odom(0.5, 0.0, 0.0, 0.5, 0.2, 0.4);
  EXPECT_NEAR(p.x, 0.1 * std::cos(0.5), 1e-12);
  EXPECT_NEAR(d.yaw_rate(), 0.4, 1e-12);                   // odom angular.z until the IMU
  d.on_imu(0.9, 2.0, 0.1);                                 // IMU yaw differs from the O yaw
  p = d.on_odom(1.0, 0.0, 0.0, 0.5, 0.0, 0.0);
  EXPECT_TRUE(d.imu_seen());
  EXPECT_NEAR(p.yaw, 0.5, 1e-12);                          // O stays continuous
  d.on_imu(1.4, 2.3, 0.1);
  p = d.on_odom(1.5, 0.0, 0.0, 0.5, 0.0, 0.0);
  EXPECT_NEAR(p.yaw, 0.8, 1e-12);                          // then O turns with the IMU
  EXPECT_NEAR(d.yaw_rate(), 0.1, 1e-12);
}

TEST(DeadReckoner, RestartsWhenTheClockGoesBack)
{
  DeadReckoner d;
  d.on_odom(5.0, 0.0, 0.0, 0.0, 0.2, 0.0);
  d.on_odom(6.0, 0.0, 0.0, 0.0, 0.2, 0.0);
  EXPECT_NEAR(d.pose().x, 0.2, 1e-12);
  const Pose2 p = d.on_odom(1.0, 3.0, 4.0, 0.0, 0.2, 0.0);   // simulator reset
  EXPECT_NEAR(p.x, 3.0, 1e-12);
  EXPECT_NEAR(p.y, 4.0, 1e-12);
}

TEST(DeadReckoner, ImuStaleThenOdomHeadingThenResume)
{
  DeadReckoner d;                                          // IMU timeout 0.5 s
  d.on_imu(0.0, 1.0, 0.0);
  Pose2 p = d.on_odom(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  p = d.on_odom(0.4, 0.0, 0.0, 3.0, 0.0, 0.5);             // newest IMU 0.4 s old: still the heading
  EXPECT_FALSE(d.imu_stale());
  EXPECT_NEAR(p.yaw, 1.0, 1e-12);
  p = d.on_odom(0.6, 0.0, 0.0, 3.0, 0.2, 0.5);             // 0.6 s old: stale, odom angular.z
  EXPECT_TRUE(d.imu_stale());
  EXPECT_NEAR(p.yaw, 1.1, 1e-12);                          // 1.0 + 0.5 rad/s * 0.2 s
  EXPECT_NEAR(p.x, 0.2 * 0.2 * std::cos(1.05), 1e-12);     // mid-step heading, odom yaw 3.0 unused
  EXPECT_NEAR(d.yaw_rate(), 0.5, 1e-12);                   // extrapolation with odom angular.z
  p = d.on_odom(1.0, 0.0, 0.0, 3.0, 0.0, 0.5);
  EXPECT_NEAR(p.yaw, 1.3, 1e-12);
  d.on_imu(1.05, 2.0, 0.1);                                // /imu returns at another yaw
  EXPECT_FALSE(d.imu_stale());
  p = d.on_odom(1.1, 0.0, 0.0, 3.0, 0.0, 9.0);
  EXPECT_NEAR(p.yaw, 1.3, 1e-12);                          // O stays continuous (new offset)
  d.on_imu(1.15, 2.2, 0.1);
  p = d.on_odom(1.2, 0.0, 0.0, 3.0, 0.0, 9.0);
  EXPECT_NEAR(p.yaw, 1.5, 1e-12);                          // then O turns with the IMU again
  EXPECT_NEAR(d.yaw_rate(), 0.1, 1e-12);
}

TEST(PoseHistory, InterpolatesAndExtrapolates)
{
  PoseHistory h;
  h.add(0.0, {0.0, 0.0, 3.0}, 0.2, 0.0);
  h.add(1.0, {0.2, 0.0, -3.0}, 0.2, 0.0);
  const Pose2 m = h.at(0.5);
  EXPECT_NEAR(m.x, 0.1, 1e-12);
  EXPECT_NEAR(std::abs(m.yaw), M_PI, 1e-9);           // 3.0 -> -3.0 the short way, through pi
  const Pose2 e = h.at(5.0);                           // extrapolation capped at 0.1 s
  EXPECT_NEAR(e.x, 0.2 + 0.2 * 0.1 * std::cos(-3.0), 1e-9);
  EXPECT_NEAR(h.at(-1.0).x, 0.0, 1e-12);
}

TEST(PathBuffer, LocalPathIsFixedAtItsStampPose)
{
  PoseHistory h;
  for (int i = 0; i <= 50; ++i) {h.add(i * 0.02, {0.2 * i * 0.02, 0.0, 0.0}, 0.2, 0.0);}
  PathBuffer b;
  b.set_local(0.5, h.at(0.5), {{{0.3, 0.0}, 1.0}, {{0.32, 0.0}, 0.6}}, 0.25);
  ASSERT_EQ(b.points().size(), 2u);
  EXPECT_NEAR(b.points()[0].p.x, 0.4, 1e-9);           // robot was at x = 0.1 at the stamp
  EXPECT_NEAR(b.points()[1].conf, 0.6, 1e-12);
  EXPECT_NEAR(b.stamp(), 0.5, 1e-12);
  EXPECT_NEAR(b.speed_limit(), 0.25, 1e-12);
  EXPECT_TRUE(b.local_seen());
}

TEST(PathBuffer, AnchorMapsThePythonFrameToOdom)
{
  PathBuffer b;
  b.set_anchor({1.0, 2.0, M_PI / 2}, {0.0, 0.0, 0.0});    // robot: P (1, 2, 90 deg) == O origin
  b.set_line_path(0.0, {{1.0, 2.0}, {1.0, 2.5}}, EndState::T, Pt{1.0, 2.5});
  ASSERT_TRUE(b.t_point().has_value());
  EXPECT_NEAR(b.t_point()->x, 0.5, 1e-9);
  EXPECT_NEAR(b.t_point()->y, 0.0, 1e-9);
  EXPECT_NEAR(b.points()[1].p.x, 0.5, 1e-9);
  EXPECT_EQ(b.end(), EndState::T);
}

TEST(PathBuffer, LinePathPointsOnlyUntilALocalPathCame)
{
  PathBuffer b;
  b.set_line_path(1.0, {{0.1, 0.0}, {0.2, 0.0}}, EndState::Open, std::nullopt);
  EXPECT_TRUE(b.has_path());
  EXPECT_FALSE(b.local_seen());
  EXPECT_EQ(b.points().size(), 2u);
  b.set_local(2.0, Pose2{}, {{{0.5, 0.0}, 1.0}, {{0.52, 0.0}, 1.0}, {{0.54, 0.0}, 1.0}}, 0.0);
  b.set_line_path(3.0, {{0.1, 0.0}}, EndState::T, Pt{0.6, 0.0});
  EXPECT_EQ(b.points().size(), 3u);                    // still the local path
  EXPECT_NEAR(b.stamp(), 2.0, 1e-12);
  EXPECT_EQ(b.end(), EndState::T);
  EXPECT_TRUE(std::isinf(b.speed_limit()));            // 0 in a LocalPath = no limit
  b.set_line_path(4.0, {}, EndState::Open, Pt{9.0, 9.0});
  EXPECT_NEAR(b.t_point()->x, 0.6, 1e-12);             // the finish T latches
}

TEST(PathBuffer, PruneDropsPassedPointsAtMost30PerCall)
{
  std::vector<PathPoint> pts;
  for (int i = 0; i <= 60; ++i) {pts.push_back({{i * 0.02, 0.0}, 1.0});}
  PathBuffer b;
  b.set_local(0.0, Pose2{}, pts, 0.0);
  b.prune({0.115, 0.0});
  EXPECT_NEAR(b.points().front().p.x, 0.12, 1e-9);
  b.prune({1.0, 0.0});
  EXPECT_NEAR(b.points().front().p.x, 0.72, 1e-9);     // 30 more dropped
}

TEST(PathBuffer, EndStateFromString)
{
  EXPECT_EQ(end_state_from("t"), EndState::T);
  EXPECT_EQ(end_state_from("len"), EndState::Len);
  EXPECT_EQ(end_state_from("open"), EndState::Open);
  EXPECT_EQ(end_state_from("?"), EndState::Open);
}
```

`CMakeLists.txt` 시험 블록에 추가:

```cmake
  ament_add_gtest(test_local_path_buffer test/test_local_path_buffer.cpp)
  target_link_libraries(test_local_path_buffer local_control)
```

- [ ] **Step 2: 실패 확인**

Run: `lab "$CB --packages-select line_follower_control" 2>&1 | tail -5`
Expected: FAIL — `path_buffer.hpp` 없음.

- [ ] **Step 3: 구현** — `include/line_follower_control/local/path_buffer.hpp`

```cpp
#pragma once

#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "line_follower_control/local/geometry.hpp"

namespace line_follower_control::local
{
enum class EndState {Open, T, Len};
EndState end_state_from(const std::string & s);      // 'open' | 't' | 'len' (anything else: Open)

struct PathPoint
{
  Pt p;
  double conf{1.0};
};

// Internal frame O (spec 3.1): heading from the IMU, position integrated from the /odom forward
// speed along that heading (Gazebo: the wheels slip, /odom yaw read 0.0 deg while the body had
// turned 79.8 deg). The first /odom message sets the origin at the odom position. Until the first
// IMU sample the /odom yaw is used; when the IMU starts later, a constant offset keeps O continuous
// (offset 0 when the IMU comes first, the normal case). When the newest IMU sample is older than
// imu_timeout_s at an /odom update, the heading is integrated from the /odom angular.z from the
// last heading; the next IMU sample takes over again with a new constant offset (O continuous).
class DeadReckoner
{
public:
  explicit DeadReckoner(double imu_timeout_s = 0.5)
  : imu_timeout_(imu_timeout_s) {}
  // /imu: header stamp, yaw of orientation (as node_core.on_imu) and angular_velocity.z
  void on_imu(double t, double yaw, double w);
  // /odom: stamp, position, yaw of orientation, twist linear.x and angular.z. Returns the new O pose.
  Pose2 on_odom(double t, double x, double y, double odom_yaw, double v, double odom_w);
  bool started() const {return started_;}
  bool imu_seen() const {return imu_seen_;}
  bool imu_stale() const {return imu_stale_;}       // heading from odom angular.z until the next IMU
  Pose2 pose() const {return pose_;}
  // yaw rate for PoseHistory extrapolation: IMU angular_velocity.z (odom angular.z before the IMU
  // and while it is stale)
  double yaw_rate() const {return imu_seen_ && !imu_stale_ ? imu_w_ : odom_w_;}

private:
  double imu_timeout_;
  bool started_{false};
  bool imu_seen_{false};
  bool imu_stale_{false};
  double t_{0.0};
  double imu_t_{0.0};
  double imu_yaw_{0.0};
  double imu_w_{0.0};
  double odom_w_{0.0};
  double yaw_off_{0.0};
  Pose2 pose_{};
};

// O poses (DeadReckoner) with stamps. at(t) interpolates; past the newest sample it
// extrapolates with that sample's (v, w) = (odom linear speed, IMU yaw rate) for at most
// max_extra seconds; before the oldest it returns the oldest.
class PoseHistory
{
public:
  explicit PoseHistory(double keep_s = 2.0)
  : keep_(keep_s) {}
  void add(double t, const Pose2 & pose, double v, double w);
  bool empty() const {return s_.empty();}
  Pose2 latest() const;
  Pose2 at(double t, double max_extra = 0.1) const;

private:
  struct Sample
  {
    double t;
    Pose2 pose;
    double v;
    double w;
  };
  std::deque<Sample> s_;
  double keep_;
};

// The path control drives, fixed in frame O when it arrives (spec 3.1).
class PathBuffer
{
public:
  // /lf/pose: Python pose P(t) and the O pose O(t) at the same time -> T_PO = P o O^-1.
  void set_anchor(const Pose2 & p_pose, const Pose2 & o_pose);
  bool has_anchor() const {return anchored_;}
  Pt p_to_o(const Pt & p) const;
  // /lf/local_path: points in the robot frame at `stamp`; o_at_stamp = O pose then.
  void set_local(
    double stamp, const Pose2 & o_at_stamp, const std::vector<PathPoint> & robot_pts,
    double speed_limit);
  // /lf/path: end state and finish T always; its points only while no local path has come.
  void set_line_path(
    double stamp, const std::vector<Pt> & p_pts, EndState end, std::optional<Pt> t_point_p);
  // Drop points the axle has passed (planning/rule.py RulePlanner.prune), at most 30 per call.
  void prune(const Pt & robot);

  bool has_path() const {return has_path_;}
  bool local_seen() const {return local_seen_;}
  double stamp() const {return stamp_;}
  double speed_limit() const {return speed_limit_;}
  EndState end() const {return end_;}
  std::optional<Pt> t_point() const;                                // frame O
  const std::vector<PathPoint> & points() const {return pts_;}     // frame O, nearest first

private:
  std::vector<PathPoint> pts_;
  bool has_path_{false};
  bool local_seen_{false};
  bool anchored_{false};
  double stamp_{-std::numeric_limits<double>::infinity()};
  double speed_limit_{std::numeric_limits<double>::infinity()};
  EndState end_{EndState::Open};
  std::optional<Pt> t_point_p_;
  Pose2 t_po_{};
};
}  // namespace line_follower_control::local
```

`src/local/path_buffer.cpp`

```cpp
#include "line_follower_control/local/path_buffer.hpp"

#include <algorithm>
#include <cmath>

namespace line_follower_control::local
{
EndState end_state_from(const std::string & s)
{
  if (s == "t") {return EndState::T;}
  if (s == "len") {return EndState::Len;}
  return EndState::Open;
}

void DeadReckoner::on_imu(double t, double yaw, double w)
{
  // the first IMU sample, or the first after a stale gap: keep O continuous
  if ((!imu_seen_ || imu_stale_) && started_) {yaw_off_ = wrap(pose_.yaw - yaw);}
  imu_seen_ = true;
  imu_stale_ = false;
  imu_t_ = t;
  imu_yaw_ = yaw;
  imu_w_ = w;
}

Pose2 DeadReckoner::on_odom(double t, double x, double y, double odom_yaw, double v, double odom_w)
{
  odom_w_ = odom_w;
  const bool restart = !started_ || t < t_;   // first message, or the clock went back (simulator reset)
  const double dt = restart ? 0.0 : t - t_;
  if (imu_seen_ && !imu_stale_ && t - imu_t_ > imu_timeout_) {imu_stale_ = true;}
  double yaw = odom_yaw;                                          // no IMU yet (or stale at a restart)
  if (imu_seen_ && !imu_stale_) {
    yaw = wrap(imu_yaw_ + yaw_off_);
  } else if (imu_stale_ && !restart) {
    yaw = wrap(pose_.yaw + odom_w * dt);                          // IMU stale: odom angular.z
  }
  if (restart) {
    pose_ = {x, y, yaw};
    started_ = true;
  } else {
    const double ym = pose_.yaw + 0.5 * wrap(yaw - pose_.yaw);   // mid-step heading (node_core.on_odom)
    pose_ = {pose_.x + v * dt * std::cos(ym), pose_.y + v * dt * std::sin(ym), yaw};
  }
  t_ = t;
  return pose_;
}

void PoseHistory::add(double t, const Pose2 & pose, double v, double w)
{
  if (!s_.empty() && t < s_.back().t) {s_.clear();}      // the clock went back (simulator reset)
  s_.push_back({t, pose, v, w});
  while (s_.size() > 2 && s_.front().t < t - keep_) {s_.pop_front();}
}

Pose2 PoseHistory::latest() const {return s_.empty() ? Pose2{} : s_.back().pose;}

Pose2 PoseHistory::at(double t, double max_extra) const
{
  if (s_.empty()) {return Pose2{};}
  const Sample & last = s_.back();
  if (t >= last.t) {
    const double dt = std::min(max_extra, t - last.t);
    const double th = last.pose.yaw + 0.5 * last.w * dt;
    return {last.pose.x + last.v * dt * std::cos(th), last.pose.y + last.v * dt * std::sin(th),
      wrap(last.pose.yaw + last.w * dt)};
  }
  if (t <= s_.front().t) {return s_.front().pose;}
  const auto it = std::upper_bound(
    s_.begin(), s_.end(), t, [](double v, const Sample & a) {return v < a.t;});
  const Sample & b = *it;
  const Sample & a = *(it - 1);
  const double u = (t - a.t) / std::max(1e-9, b.t - a.t);
  return {a.pose.x + u * (b.pose.x - a.pose.x), a.pose.y + u * (b.pose.y - a.pose.y),
    wrap(a.pose.yaw + u * wrap(b.pose.yaw - a.pose.yaw))};
}

void PathBuffer::set_anchor(const Pose2 & p_pose, const Pose2 & o_pose)
{
  t_po_ = compose(p_pose, inverse(o_pose));
  anchored_ = true;
}

Pt PathBuffer::p_to_o(const Pt & p) const
{
  return anchored_ ? to_world(inverse(t_po_), p) : p;
}

void PathBuffer::set_local(
  double stamp, const Pose2 & o_at_stamp, const std::vector<PathPoint> & robot_pts, double speed_limit)
{
  pts_.clear();
  pts_.reserve(robot_pts.size());
  for (const auto & q : robot_pts) {pts_.push_back({to_world(o_at_stamp, q.p), q.conf});}
  stamp_ = stamp;
  speed_limit_ = speed_limit > 0.0 ? speed_limit : std::numeric_limits<double>::infinity();
  has_path_ = true;
  local_seen_ = true;
}

void PathBuffer::set_line_path(
  double stamp, const std::vector<Pt> & p_pts, EndState end, std::optional<Pt> t_point_p)
{
  end_ = end;
  if (t_point_p && !t_point_p_) {t_point_p_ = t_point_p;}   // the finish T latches (as control_node)
  if (local_seen_) {return;}
  pts_.clear();
  for (const auto & p : p_pts) {pts_.push_back({p_to_o(p), 1.0});}
  stamp_ = stamp;
  speed_limit_ = std::numeric_limits<double>::infinity();
  has_path_ = true;
}

void PathBuffer::prune(const Pt & r)
{
  std::size_t n = 0;
  while (n + 1 < pts_.size() && n < 30) {
    const Pt & a = pts_[n].p;
    const Pt & b = pts_[n + 1].p;
    const double ux = b.x - a.x, uy = b.y - a.y;
    if ((r.x - a.x) * ux + (r.y - a.y) * uy <= 0.5 * (ux * ux + uy * uy)) {break;}
    ++n;
  }
  pts_.erase(pts_.begin(), pts_.begin() + static_cast<std::ptrdiff_t>(n));
}

std::optional<Pt> PathBuffer::t_point() const
{
  if (!t_point_p_) {return std::nullopt;}
  return p_to_o(*t_point_p_);
}
}  // namespace line_follower_control::local
```

`CMakeLists.txt`: `add_library(local_control src/local/geometry.cpp src/local/path_buffer.cpp)`.

- [ ] **Step 4: 통과 확인**

Run: `lab "$CB --packages-select line_follower_control && export ROS_DOMAIN_ID=78 && $CT --packages-select line_follower_control --ctest-args -R test_local && $CR" 2>&1 | tail -8`
Expected: `test_local_geometry` 5개, `test_local_path_buffer` 10개(DeadReckoner 4, PoseHistory 1, PathBuffer 5) 모두 PASS.

- [ ] **Step 5: Commit**

```bash
git add src/line_follower_control/CMakeLists.txt src/line_follower_control/include/line_follower_control/local/path_buffer.hpp \
        src/line_follower_control/src/local/path_buffer.cpp src/line_follower_control/test/test_local_path_buffer.cpp
git commit -m "control: IMU-heading dead reckoning, pose history and path buffer for the local path controller" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 3: speed planner

**Files:**
- Create: `src/line_follower_control/include/line_follower_control/local/speed_planner.hpp`
- Create: `src/line_follower_control/src/local/speed_planner.cpp`
- Create: `src/line_follower_control/test/test_local_speed.cpp`
- Modify: `src/line_follower_control/CMakeLists.txt`

**Interfaces:**
- Consumes: `Pt`, `norm`, `arc_lengths`, `resample`, `curvature`, `find_vertex`, `Vertex` (Task 1), `EndState` (Task 2).
- Produces: `struct SpeedParams {double v_straight=0.6, v_min=0.06, a_dec=0.3, a_lat=0.25, brake_margin=0.10, corner_turn_deg=50, corner_win=0.06, corner_brake_reach=0.6, corner_approach_v=0.06, corner_slow_dist=0.12, v_memory=0.18, memory_conf=0.99, step=0.03;}`, `struct SpeedInput {std::vector<Pt> rp; std::vector<double> conf; std::size_t n_usable; EndState end; std::optional<Pt> t_point; double planner_limit;}`, `struct SpeedResult {double v; double v_env; double v_vertex; std::optional<Vertex> vertex;}`, `SpeedResult plan_speed(const SpeedInput&, const SpeedParams&)`.

- [ ] **Step 1: 실패하는 시험** — `test/test_local_speed.cpp`

```cpp
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "line_follower_control/local/speed_planner.hpp"

using namespace line_follower_control::local;

namespace
{
std::vector<Pt> straight(double x0, double len, double step = 0.02)
{
  std::vector<Pt> p;
  const int n = static_cast<int>(std::round(len / step));
  for (int i = 0; i <= n; ++i) {p.push_back({x0 + i * step, 0.0});}
  return p;
}
std::vector<Pt> corner(double a, double deg, double b, double step = 0.02)
{
  std::vector<Pt> p = straight(0.0, a, step);
  const double h = deg * M_PI / 180.0;
  const int n = static_cast<int>(std::round(b / step));
  for (int i = 1; i <= n; ++i) {p.push_back({a + i * step * std::cos(h), i * step * std::sin(h)});}
  return p;
}
std::vector<Pt> arc(double r, double len, double step = 0.02)
{
  std::vector<Pt> p;
  const int n = static_cast<int>(std::round(len / step));
  for (int i = 0; i <= n; ++i) {
    const double th = i * step / r;
    p.push_back({r * std::sin(th), r * (1.0 - std::cos(th))});
  }
  return p;
}
// conf `low` for points at x >= conf_from (memory points), 1.0 elsewhere; all usable
SpeedInput input(const std::vector<Pt> & rp, EndState end, double conf_from = 1e9, double low = 1.0)
{
  SpeedInput in;
  in.rp = rp;
  in.end = end;
  for (const auto & p : rp) {in.conf.push_back(p.x >= conf_from ? low : 1.0);}
  in.n_usable = rp.size();
  return in;
}
double brake(double v, double d, double a = 0.3, double m = 0.10)
{
  return std::sqrt(v * v + 2.0 * a * std::max(0.0, d - m));
}
}  // namespace

TEST(LocalSpeed, OpenStraightBrakesForTheEndOfWhatIsSeen)
{
  const auto r = plan_speed(input(straight(0.0, 0.44), EndState::Open), SpeedParams{});
  EXPECT_NEAR(r.v, brake(0.06, 0.44), 1e-3);            // 0.456 m/s, as judge's speed_limit at v_max 0.6
  EXPECT_FALSE(r.vertex.has_value());
}

TEST(LocalSpeed, LongKnownStraightReachesVStraight)
{
  EXPECT_NEAR(plan_speed(input(straight(0.0, 0.80), EndState::Len), SpeedParams{}).v, 0.6, 1e-9);
}

TEST(LocalSpeed, ArcIsLimitedByLateralAcceleration)
{
  EXPECT_NEAR(plan_speed(input(arc(0.22, 0.45), EndState::Len), SpeedParams{}).v, std::sqrt(0.25 * 0.22), 0.01);
}

TEST(LocalSpeed, SharpCornerApproachSpeed)
{
  const auto far = plan_speed(input(corner(0.30, 90.0, 0.30), EndState::Len), SpeedParams{});
  ASSERT_TRUE(far.vertex.has_value());
  EXPECT_NEAR(far.v_vertex, brake(0.06, 0.30, 0.3, 0.12), 0.01);   // 0.334 m/s
  EXPECT_LE(far.v, far.v_vertex + 1e-9);
  EXPECT_NEAR(far.v, 0.334, 0.01);
  const auto near = plan_speed(input(corner(0.10, 90.0, 0.30), EndState::Len), SpeedParams{});
  EXPECT_NEAR(near.v, 0.06, 1e-9);                                 // inside corner_slow_dist
}

TEST(LocalSpeed, MemoryPointsCapTheSpeedAhead)
{
  const auto r = plan_speed(input(straight(0.0, 0.44), EndState::Len, 0.20, 0.6), SpeedParams{});
  EXPECT_LE(r.v_env, brake(0.18, 0.23) + 1e-9);
  EXPECT_GE(r.v_env, brake(0.18, 0.17) - 1e-9);
}

TEST(LocalSpeed, PlannerLimitAndFinish)
{
  auto in = input(straight(0.0, 0.80), EndState::Len);
  in.planner_limit = 0.2;
  EXPECT_NEAR(plan_speed(in, SpeedParams{}).v, 0.2, 1e-12);
  auto fin = input(straight(0.0, 0.40), EndState::T);
  fin.t_point = Pt{0.30, 0.0};
  EXPECT_NEAR(plan_speed(fin, SpeedParams{}).v, std::sqrt(2 * 0.3 * 0.29) + 0.04, 1e-9);
}

TEST(LocalSpeed, TooFewUsablePointsGiveVMin)
{
  auto in = input(straight(0.0, 0.40), EndState::Open);
  in.n_usable = 1;
  EXPECT_NEAR(plan_speed(in, SpeedParams{}).v_env, 0.06, 1e-12);
}
```

`CMakeLists.txt` 시험 블록에 추가:

```cmake
  ament_add_gtest(test_local_speed test/test_local_speed.cpp)
  target_link_libraries(test_local_speed local_control)
```

- [ ] **Step 2: 실패 확인**

Run: `lab "$CB --packages-select line_follower_control" 2>&1 | tail -5`
Expected: FAIL — `speed_planner.hpp` 없음.

- [ ] **Step 3: 구현** — `include/line_follower_control/local/speed_planner.hpp`

```cpp
#pragma once

#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include "line_follower_control/local/geometry.hpp"
#include "line_follower_control/local/path_buffer.hpp"

namespace line_follower_control::local
{
struct SpeedParams
{
  double v_straight{0.6};
  double v_min{0.06};
  double a_dec{0.3};              // envelope deceleration [m/s^2]
  double a_lat{0.25};
  double brake_margin{0.10};
  double corner_turn_deg{50.0};
  double corner_win{0.06};
  double corner_brake_reach{0.6};
  double corner_approach_v{0.06};
  double corner_slow_dist{0.12};
  double v_memory{0.18};
  double memory_conf{0.99};       // points below this confidence are remembered / bridged
  double step{0.03};              // resampling for the curvature [m]
};

struct SpeedInput
{
  std::vector<Pt> rp;             // path ahead, robot frame, nearest first
  std::vector<double> conf;       // same size as rp
  std::size_t n_usable{0};        // leading points with conf >= conf_usable
  EndState end{EndState::Open};
  std::optional<Pt> t_point;      // finish T, robot frame
  double planner_limit{std::numeric_limits<double>::infinity()};
};

struct SpeedResult
{
  double v{0.0};                  // min of all limits below and v_straight
  double v_env{0.0};              // braking envelope: curvature, memory points, end of the known path
  double v_vertex{std::numeric_limits<double>::infinity()};
  std::optional<Vertex> vertex;
};

SpeedResult plan_speed(const SpeedInput & in, const SpeedParams & p);
}  // namespace line_follower_control::local
```

`src/local/speed_planner.cpp`

```cpp
#include "line_follower_control/local/speed_planner.hpp"

#include <algorithm>
#include <cmath>

namespace line_follower_control::local
{
namespace
{
double brake(double v_target, double dist, double a_dec, double margin)
{
  return std::sqrt(v_target * v_target + 2.0 * a_dec * std::max(0.0, dist - margin));
}
}  // namespace

SpeedResult plan_speed(const SpeedInput & in, const SpeedParams & p)
{
  const double inf = std::numeric_limits<double>::infinity();
  SpeedResult r;
  r.v_env = p.v_straight;
  const std::size_t n = std::min(in.n_usable, in.rp.size());
  if (n >= 2) {
    const std::vector<Pt> u(in.rp.begin(), in.rp.begin() + static_cast<std::ptrdiff_t>(n));
    const auto su = arc_lengths(u);
    const double s0 = norm(u.front());
    const auto q = resample(u, p.step);
    const auto kap = curvature(q, p.step);
    std::size_t j = 0;                                  // segment of u holding q[i], for its confidence
    for (std::size_t i = 0; i < q.size(); ++i) {
      const double t = static_cast<double>(i) * p.step;
      while (j + 2 < n && su[j + 1] < t) {++j;}
      const double c = std::min(in.conf[j], in.conf[j + 1]);
      double vc = kap[i] > 1e-6 ? std::sqrt(p.a_lat / kap[i]) : inf;
      if (c < p.memory_conf) {vc = std::min(vc, p.v_memory);}
      vc = std::clamp(vc, p.v_min, p.v_straight);
      r.v_env = std::min(r.v_env, brake(vc, s0 + t + 0.5 * p.step, p.a_dec, p.brake_margin));
    }
    const double s_end = s0 + su.back();
    const bool open = in.end == EndState::Open || n < in.rp.size();
    if (in.end == EndState::T && in.t_point) {
      // as control/rule.py: reach the finish radius instead of stopping short of it
      const double d = norm(*in.t_point);
      r.v_env = std::min(r.v_env, std::sqrt(2.0 * p.a_dec * std::max(0.0, d - 0.01)) + 0.04);
    } else if (open) {
      r.v_env = std::min(r.v_env, brake(p.v_min, s_end, p.a_dec, p.brake_margin));
    }
  } else {
    r.v_env = p.v_min;
  }
  r.vertex = find_vertex(in.rp, p.corner_brake_reach, p.corner_win, p.corner_turn_deg);
  if (r.vertex) {
    r.v_vertex = brake(p.corner_approach_v, norm(r.vertex->p), p.a_dec, p.corner_slow_dist);
  }
  r.v = std::min({r.v_env, r.v_vertex, in.planner_limit, p.v_straight});
  return r;
}
}  // namespace line_follower_control::local
```

`CMakeLists.txt`: `local_control`에 `src/local/speed_planner.cpp` 추가.

- [ ] **Step 4: 통과 확인**

Run: `lab "$CB --packages-select line_follower_control && export ROS_DOMAIN_ID=78 && $CT --packages-select line_follower_control --ctest-args -R test_local && $CR" 2>&1 | tail -8`
Expected: `test_local_*` 3개 실행 파일 모두 PASS.

- [ ] **Step 5: Commit**

```bash
git add src/line_follower_control/CMakeLists.txt src/line_follower_control/include/line_follower_control/local/speed_planner.hpp \
        src/line_follower_control/src/local/speed_planner.cpp src/line_follower_control/test/test_local_speed.cpp
git commit -m "control: braking-envelope speed planner (straights fast, sharp corners slow)" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 4: tracker (상태 머신, 조향, 각속도 제한, 결승, 탐색)

조향 규칙 두 가지(spec 7장):
- **각속도 제한 `yaw_acc_max`(기본 1.5 rad/s², 0 = 끔):** 상태가 ω를 계산해 ±`omega_max`로 자른 뒤, 목표를 향해 도는 모든 상태(TRACK·HOLD·PREDICT의 pure pursuit, 제자리 선회)에서 제동 상한 `|ω| ≤ sqrt(2·yaw_acc_max·|α|)`(α: 조향 목표의 로봇 기준 방위, 목표를 바라볼 때 회전을 멈출 수 있다)를 걸고, 이어서 변화율 제한 `|ω − ω_prev| ≤ yaw_acc_max·dt`(ω_prev: tracker의 직전 출력 ω)를 건다. 탐색 회전(LOST, 경로 없음)은 변화율 제한만 쓴다. 정지 출력(DONE, LOST 진입 뒤 제동·직진, WAIT)은 곧바로 0이고 ω_prev를 0으로 되돌린다(`halt()`와 LOST 분기가 `w_prev_ = 0`). 근거: Gazebo 차체 yaw rate는 약 2.2 rad/s²로만 바뀌어 제한 없는 선회 명령은 방향을 약 90° 지나친다(spec 1.2).
- **코너 미리보기 줄이기 `corner_ld_shrink`(기본 false):** 참일 때만 꼭짓점이 미리보기 안에 있으면 `ld = max(corner_ld_min, d_v)`. judge 경로 ablation에서 줄이기가 코너 지나침과 더 큰 조향을 낳아 기본은 끈다.

**Files:**
- Create: `src/line_follower_control/include/line_follower_control/local/tracker.hpp`
- Create: `src/line_follower_control/src/local/tracker.cpp`
- Create: `src/line_follower_control/test/test_local_tracker.cpp`
- Modify: `src/line_follower_control/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 1–3 전부(`PathBuffer`, `plan_speed`, `SpeedParams`, `SpeedInput`, `SpeedResult`, `to_local`, `norm`, `arc_lengths`).
- Produces: `enum class State {Wait, Track, Hold, Predict, Lost, Done}`, `const char * state_name(State)`, `struct TrackerParams` (아래 필드. 이번 개정의 새 필드: `double yaw_acc_max{1.5}`, `bool corner_ld_shrink{false}`), `struct TickInput {double now; Pose2 robot; double pitch_f; bool rocking;}`, `struct Command {double v, w; State state; double age, v_env, v_vertex, planner_limit, conf_target, usable_len; bool spinning, finished_now; Pt target;}`, `class Tracker {explicit Tracker(TrackerParams); Command tick(const TickInput&, PathBuffer&); State state() const;}`.

- [ ] **Step 1: 실패하는 시험** — `test/test_local_tracker.cpp`

```cpp
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "line_follower_control/local/tracker.hpp"

using namespace line_follower_control::local;

namespace
{
std::vector<PathPoint> line_ahead()        // 0.02 .. 0.46 m straight ahead, all seen
{
  std::vector<PathPoint> v;
  for (int i = 0; i <= 22; ++i) {v.push_back({{0.02 + 0.02 * i, 0.0}, 1.0});}
  return v;
}
std::vector<PathPoint> ray(double deg)     // 0.02 .. 0.40 m along a direction
{
  std::vector<PathPoint> v;
  const double h = deg * M_PI / 180.0;
  for (int i = 1; i <= 20; ++i) {v.push_back({{0.02 * i * std::cos(h), 0.02 * i * std::sin(h)}, 1.0});}
  return v;
}
std::vector<PathPoint> left_corner()       // 0.02 .. 0.08 m ahead, then 90 deg left (2.5 cm points)
{
  std::vector<PathPoint> v;
  for (int i = 1; i <= 4; ++i) {v.push_back({{0.02 * i, 0.0}, 1.0});}
  for (int k = 1; k <= 8; ++k) {v.push_back({{0.08, 0.025 * k}, 1.0});}
  return v;
}
struct Rig
{
  TrackerParams p;
  Tracker t;
  PathBuffer b;
  double now{0.0};
  explicit Rig(TrackerParams params = TrackerParams{})
  : p(params), t(params) {}
  Command step(const std::vector<PathPoint> * feed)     // nullptr: no new path this tick (10 ms)
  {
    now += 0.01;
    if (feed) {b.set_local(now, Pose2{}, *feed, 0.0);}
    return t.tick({now, Pose2{}, 0.0, false}, b);
  }
};
}  // namespace

TEST(LocalTracker, WaitsForAPathAndTheStartHold)
{
  TrackerParams p;
  p.start_hold_s = 0.5;
  Rig r(p);
  EXPECT_EQ(r.step(nullptr).state, State::Wait);
  const auto line = line_ahead();
  for (int i = 0; i < 40; ++i) {EXPECT_EQ(r.step(&line).state, State::Wait);}
  Command c;
  for (int i = 0; i < 20; ++i) {c = r.step(&line);}
  EXPECT_EQ(c.state, State::Track);
  EXPECT_GT(c.v, 0.0);
}

TEST(LocalTracker, AcceleratesToTheEnvelopeOnAFreshStraight)
{
  Rig r;
  const auto line = line_ahead();
  Command c = r.step(&line);
  EXPECT_EQ(c.state, State::Track);
  EXPECT_NEAR(c.v, 0.06, 1e-9);                                  // first tick: straight to v_min
  for (int i = 0; i < 200; ++i) {c = r.step(&line);}
  EXPECT_NEAR(c.v, std::sqrt(0.06 * 0.06 + 2 * 0.3 * 0.36), 2e-3);   // open end 0.46 m ahead
  EXPECT_NEAR(c.w, 0.0, 1e-9);
}

TEST(LocalTracker, HoldsThenStopsAndSearchesWhenInputsStop)
{
  Rig r;
  const auto line = line_ahead();
  Command c;
  for (int i = 0; i < 200; ++i) {c = r.step(&line);}
  const double v_track = c.v;
  for (int i = 0; i < 20; ++i) {c = r.step(nullptr);}           // 0.2 s without a path
  EXPECT_EQ(c.state, State::Hold);
  EXPECT_LT(c.v, v_track);
  EXPECT_GE(c.v, v_track - 0.8 * 0.2 - 1e-9);                    // braking limited by a_brake
  for (int i = 0; i < 30; ++i) {c = r.step(nullptr);}           // age 0.5 s
  EXPECT_NEAR(c.v, v_track * (1.0 - 0.5 / 1.0), 0.01);           // HOLD cap v_track (1 - age / t_lost)
  for (int i = 0; i < 300; ++i) {c = r.step(nullptr);}          // past t_lost, braked to 0
  EXPECT_EQ(c.state, State::Lost);
  EXPECT_NEAR(c.v, 0.0, 1e-12);
  EXPECT_NEAR(c.w, 0.8, 1e-12);                                  // no turn yet: search to the left
}

TEST(LocalTracker, PredictsSlowlyGivesUpAndRecovers)
{
  TrackerParams p;
  p.predict_max_dist = 0.01;
  Rig r(p);
  std::vector<PathPoint> path{{{0.02, 0.0}, 1.0}, {{0.04, 0.0}, 1.0}};   // 4 cm seen, then predicted
  for (int i = 0; i < 10; ++i) {path.push_back({{0.06 + 0.02 * i, 0.0}, 0.4 - 0.03 * i});}
  Command c = r.step(&path);
  EXPECT_EQ(c.state, State::Predict);
  EXPECT_LE(c.v, 0.10 + 1e-12);
  for (int i = 0; i < 50; ++i) {c = r.step(&path);}
  EXPECT_EQ(c.state, State::Lost);
  const auto line = line_ahead();
  c = r.step(&line);
  EXPECT_EQ(c.state, State::Track);
}

TEST(LocalTracker, PivotsOnTargetsBesideTheRobotWithHysteresis)
{
  TrackerParams p;
  p.yaw_acc_max = 0.0;                                           // the unlimited (old) outputs
  Rig r(p);
  const auto left90 = ray(90.0), left40 = ray(40.0), left10 = ray(10.0);
  Command c = r.step(&left90);
  EXPECT_TRUE(c.spinning);
  EXPECT_NEAR(c.v, 0.0, 1e-12);
  EXPECT_NEAR(c.w, 1.0, 1e-12);                                  // 2.5 * 90 deg capped at corner_pivot_w
  c = r.step(&left40);
  EXPECT_TRUE(c.spinning);                                       // still above corner_align_deg
  c = r.step(&left10);
  EXPECT_FALSE(c.spinning);
  EXPECT_GT(c.w, 0.0);
}

TEST(LocalTracker, StopsForGoodAtTheFinish)
{
  Rig r;
  r.b.set_line_path(0.0, {{0.02, 0.0}, {0.04, 0.0}, {0.06, 0.0}}, EndState::T, Pt{0.0, 0.05});
  Command c = r.step(nullptr);
  EXPECT_EQ(c.state, State::Done);
  EXPECT_TRUE(c.finished_now);
  c = r.step(nullptr);
  EXPECT_EQ(c.state, State::Done);
  EXPECT_FALSE(c.finished_now);
  EXPECT_NEAR(c.v, 0.0, 1e-12);
}

TEST(LocalTracker, SearchesTowardTheLastTurn)
{
  Rig r;
  const auto right = ray(-40.0);
  Command c;
  for (int i = 0; i < 5; ++i) {c = r.step(&right);}
  EXPECT_LT(c.w, -0.05);
  for (int i = 0; i < 400; ++i) {c = r.step(nullptr);}
  EXPECT_EQ(c.state, State::Lost);
  EXPECT_NEAR(c.w, -0.8, 1e-12);
}

TEST(LocalTracker, YawRateSlewBoundsAStepOfTheTarget)
{
  Rig r;                                                         // yaw_acc_max 1.5 (default)
  const auto line = line_ahead(), left = ray(40.0);
  Command c;
  for (int i = 0; i < 50; ++i) {c = r.step(&line);}
  EXPECT_NEAR(c.w, 0.0, 1e-9);
  double w_prev = c.w;
  for (int i = 0; i < 30; ++i) {
    c = r.step(&left);
    EXPECT_LE(std::abs(c.w - w_prev), 1.5 * 0.01 + 1e-12);       // |w - w_prev| <= yaw_acc_max * dt
    w_prev = c.w;
  }
  EXPECT_NEAR(c.w, 30 * 1.5 * 0.01, 1e-9);                       // still ramping up after 0.3 s
  TrackerParams p;
  p.yaw_acc_max = 0.0;
  Rig old(p);
  for (int i = 0; i < 50; ++i) {old.step(&line);}
  EXPECT_GT(old.step(&left).w, 1.0);                             // unlimited: jumps at once
}

TEST(LocalTracker, YawRateBrakingCapAtTheTargetBearing)
{
  TrackerParams p;
  p.yaw_acc_max = 0.3;
  Rig r(p);
  const auto left70 = ray(70.0);
  Command c;
  for (int i = 0; i < 400; ++i) {c = r.step(&left70);}           // the slew alone would allow 1.2
  EXPECT_TRUE(c.spinning);
  EXPECT_NEAR(c.v, 0.0, 1e-12);
  EXPECT_NEAR(c.w, std::sqrt(2.0 * 0.3 * 70.0 * M_PI / 180.0), 1e-9);   // 0.856 < corner_pivot_w 1.0
}

TEST(LocalTracker, StopOutputsAreImmediateZeroAndRestartTheSlew)
{
  Rig r;
  const auto left = ray(40.0);
  Command c;
  for (int i = 0; i < 100; ++i) {c = r.step(&left);}
  EXPECT_GT(c.w, 0.5);
  bool zeroed = false;
  double w_prev = c.w;
  for (int i = 0; i < 400; ++i) {
    c = r.step(nullptr);
    if (c.state == State::Lost && !zeroed) {
      EXPECT_NEAR(c.w, 0.0, 1e-12);                              // input lost: zero at once
      zeroed = true;
    } else if (zeroed) {
      EXPECT_LE(std::abs(c.w - w_prev), 1.5 * 0.01 + 1e-12);     // search turn: slew from 0
    }
    w_prev = c.w;
  }
  EXPECT_TRUE(zeroed);
  EXPECT_NEAR(c.w, 0.8, 1e-12);
  r.b.set_line_path(r.now, {}, EndState::T, Pt{0.0, 0.05});
  c = r.step(nullptr);
  EXPECT_EQ(c.state, State::Done);
  EXPECT_NEAR(c.w, 0.0, 1e-12);                                  // finish: zero at once
}

TEST(LocalTracker, YawAccMaxZeroGivesTheUnlimitedPursuit)
{
  TrackerParams p;
  p.yaw_acc_max = 0.0;
  Rig r(p);
  const auto left = ray(40.0);
  const Command c = r.step(&left);
  const double d2 = c.target.x * c.target.x + c.target.y * c.target.y;
  EXPECT_NEAR(c.w, 2.0 * c.v * c.target.y / d2, 1e-12);          // w = 2 v y / d^2, no limit
  EXPECT_GT(c.w, 0.5);
  Rig lim;
  EXPECT_NEAR(lim.step(&left).w, 1.5 * 0.01, 1e-12);             // default: one slew step
}

TEST(LocalTracker, CornerLookaheadShrinkIsOptional)
{
  const auto path = left_corner();
  Rig off;                                                       // corner_ld_shrink false (default)
  Command c = off.step(&path);
  EXPECT_EQ(c.state, State::Track);
  EXPECT_GE(norm(c.target), 0.10 - 1e-12);                       // ld = lookahead_min: not shrunk
  EXPECT_NEAR(c.target.x, 0.08, 1e-12);
  EXPECT_NEAR(c.target.y, 0.075, 1e-12);                         // past the vertex, on the new leg
  TrackerParams p;
  p.corner_ld_shrink = true;
  Rig on(p);
  c = on.step(&path);
  EXPECT_NEAR(c.target.x, 0.08, 1e-12);                          // ld = max(corner_ld_min, d_v) = 0.08:
  EXPECT_NEAR(c.target.y, 0.0, 1e-12);                           // the vertex itself
}
```

`CMakeLists.txt` 시험 블록에 추가:

```cmake
  ament_add_gtest(test_local_tracker test/test_local_tracker.cpp)
  target_link_libraries(test_local_tracker local_control)
```

- [ ] **Step 2: 실패 확인**

Run: `lab "$CB --packages-select line_follower_control" 2>&1 | tail -5`
Expected: FAIL — `tracker.hpp` 없음.

- [ ] **Step 3: 구현** — `include/line_follower_control/local/tracker.hpp`

```cpp
#pragma once

#include <optional>

#include "line_follower_control/local/path_buffer.hpp"
#include "line_follower_control/local/speed_planner.hpp"

namespace line_follower_control::local
{
enum class State {Wait, Track, Hold, Predict, Lost, Done};
const char * state_name(State s);

struct TrackerParams
{
  SpeedParams speed;
  double a_acc{0.6};
  double a_brake{0.8};            // largest speed drop per second the ramp allows [m/s^2]
  double omega_max{3.0};
  double yaw_acc_max{1.5};        // yaw-rate limit [rad/s^2]: braking cap + slew (spec 7), 0 = off
  double lookahead_min{0.10};
  double lookahead_gain{0.30};
  double corner_ld_min{0.03};
  bool corner_ld_shrink{false};   // shrink the look-ahead to the vertex distance (spec 7), off by default
  double spin_alpha_deg{60.0};
  double corner_align_deg{20.0};
  double spin_gain{2.5};
  double corner_pivot_w{1.0};
  double corner_pivot_v{0.0};
  double conf_usable{0.5};
  double v_predict{0.10};
  double predict_max_dist{0.45};
  double t_stale{0.15};
  double t_lost{1.0};
  double min_usable_len{0.05};
  bool use_planner_limit{true};
  double v_hill{0.30};
  double hill_pitch_deg{3.0};
  double rock_v_cap{0.0};
  double start_hold_s{0.0};
  double finish_radius{0.15};
  double search_w{0.8};
  double search_creep{0.0};
};

struct TickInput
{
  double now{0.0};
  Pose2 robot;                    // frame O
  double pitch_f{0.0};
  bool rocking{false};
};

struct Command
{
  double v{0.0};
  double w{0.0};
  State state{State::Wait};
  double age{0.0};
  double v_env{0.0};
  double v_vertex{0.0};
  double planner_limit{0.0};
  double conf_target{0.0};
  double usable_len{0.0};
  bool spinning{false};
  bool finished_now{false};       // true only on the tick DONE starts
  Pt target;                      // pure pursuit target, robot frame
};

class Tracker
{
public:
  explicit Tracker(TrackerParams p)
  : p_(p) {}
  Command tick(const TickInput & in, PathBuffer & buf);
  State state() const {return state_;}

private:
  Command halt(State s);
  double search_turn() const;
  double slew(double w, double dt) const;

  TrackerParams p_;
  State state_{State::Wait};
  std::optional<double> t0_;
  std::optional<double> last_now_;
  double v_prev_{0.0};
  double w_prev_{0.0};
  double v_prev_track_{0.0};
  double predict_dist_{0.0};
  double blind_{0.0};
  double last_turn_{1.0};
  double end_turn_{0.0};
  bool turned_{false};
  bool pivoting_{false};
  bool braking_{false};
  bool done_{false};
};
}  // namespace line_follower_control::local
```

`src/local/tracker.cpp`

```cpp
#include "line_follower_control/local/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace line_follower_control::local
{
namespace
{
constexpr double kDeg = M_PI / 180.0;

double length_from_robot(const std::vector<Pt> & rp, std::size_t n)
{
  if (n == 0) {return 0.0;}
  double s = norm(rp[0]);
  for (std::size_t i = 1; i < n; ++i) {s += std::hypot(rp[i].x - rp[i - 1].x, rp[i].y - rp[i - 1].y);}
  return s;
}
}  // namespace

const char * state_name(State s)
{
  switch (s) {
    case State::Wait: return "WAIT";
    case State::Track: return "TRACK";
    case State::Hold: return "HOLD";
    case State::Predict: return "PREDICT";
    case State::Lost: return "LOST";
    case State::Done: return "DONE";
  }
  return "?";
}

Command Tracker::halt(State s)
{
  v_prev_ = w_prev_ = 0.0;
  pivoting_ = false;
  state_ = s;
  Command c;
  c.state = s;
  return c;
}

double Tracker::search_turn() const
{
  if (turned_) {return last_turn_;}
  return end_turn_ != 0.0 ? end_turn_ : 1.0;
}

double Tracker::slew(double w, double dt) const
{
  if (p_.yaw_acc_max <= 0.0) {return w;}
  const double dw = p_.yaw_acc_max * dt;           // |w - w_prev| <= yaw_acc_max * dt
  return std::clamp(w, w_prev_ - dw, w_prev_ + dw);
}

Command Tracker::tick(const TickInput & in, PathBuffer & buf)
{
  const double dt = last_now_ ? std::clamp(in.now - *last_now_, 0.0, 0.05) : 0.01;
  last_now_ = in.now;
  if (!t0_) {t0_ = in.now;}
  if (done_) {return halt(State::Done);}
  if (in.now - *t0_ < p_.start_hold_s || !buf.has_path()) {return halt(State::Wait);}
  if (const auto t = buf.t_point()) {
    const Pt tr = to_local(in.robot, *t);
    if (tr.x < 0.01 && norm(tr) < p_.finish_radius) {
      done_ = true;
      Command c = halt(State::Done);
      c.finished_now = true;
      return c;
    }
  }
  buf.prune({in.robot.x, in.robot.y});

  std::vector<Pt> rp;
  std::vector<double> conf;
  rp.reserve(buf.points().size());
  conf.reserve(buf.points().size());
  for (const auto & q : buf.points()) {
    rp.push_back(to_local(in.robot, q.p));
    conf.push_back(q.conf);
  }
  std::size_t n_usable = 0;
  while (n_usable < rp.size() && conf[n_usable] >= p_.conf_usable) {++n_usable;}
  const double usable_len = length_from_robot(rp, n_usable);
  const double total_len = length_from_robot(rp, rp.size());
  const double age = in.now - buf.stamp();
  const bool fresh = age <= p_.t_stale;
  const bool usable = usable_len >= p_.min_usable_len;

  State next;
  if (rp.size() < 2 || total_len < 0.02 || age > p_.t_lost) {
    next = State::Lost;
  } else if (usable) {
    next = fresh ? State::Track : State::Hold;
  } else {
    next = State::Predict;
  }
  if (next == State::Predict && predict_dist_ > p_.predict_max_dist) {next = State::Lost;}
  if (state_ == State::Lost && !(fresh && usable)) {next = State::Lost;}   // leave LOST only on a fresh path
  if (next == State::Track || next == State::Hold) {predict_dist_ = 0.0;}

  Command c;
  c.age = age;
  c.usable_len = usable_len;
  if (next == State::Lost) {
    if (state_ != State::Lost) {
      braking_ = true;
      blind_ = 0.0;
    }
    state_ = State::Lost;
    pivoting_ = false;
    c.state = State::Lost;
    if (braking_) {
      c.v = std::max(0.0, v_prev_ - p_.a_brake * dt);
      braking_ = c.v > 0.0;
    } else if (blind_ < p_.search_creep) {
      c.v = p_.speed.v_min;
      blind_ += c.v * dt;
    } else {
      c.w = slew(p_.search_w * search_turn(), dt);   // search turn: slew limit only
    }
    v_prev_ = c.v;
    w_prev_ = c.w;
    return c;
  }

  // speed
  const double inf = std::numeric_limits<double>::infinity();
  SpeedInput si;
  si.rp = rp;
  si.conf = conf;
  si.n_usable = n_usable;
  si.end = buf.end();
  if (const auto t = buf.t_point()) {si.t_point = to_local(in.robot, *t);}
  si.planner_limit = p_.use_planner_limit ? buf.speed_limit() : inf;
  const SpeedResult sr = plan_speed(si, p_.speed);

  // pure pursuit target (look-ahead from the last command: one tick of lag at 100 Hz)
  double ld = p_.lookahead_min + p_.lookahead_gain * v_prev_;
  if (p_.corner_ld_shrink && sr.vertex) {          // optional, off by default (spec 7)
    ld = std::max(p_.corner_ld_min, std::min(ld, norm(sr.vertex->p)));
  }
  std::size_t ti = rp.size() - 1;
  for (std::size_t i = 0; i < rp.size(); ++i) {
    if (norm(rp[i]) >= ld) {
      ti = i;
      break;
    }
  }
  const Pt tgt = rp[ti];

  double vt = next == State::Predict ? std::min({p_.v_predict, sr.v_vertex, si.planner_limit}) : sr.v;
  if (!fresh) {vt = std::min(vt, std::max(p_.speed.v_min, v_prev_track_ * (1.0 - age / p_.t_lost)));}
  if (next == State::Predict) {
    vt = std::min(vt, std::clamp(p_.v_predict * conf[ti] / 0.4, p_.speed.v_min, p_.v_predict));
  }
  if (std::abs(in.pitch_f) > p_.hill_pitch_deg * kDeg) {vt = std::min(vt, p_.v_hill);}
  if (in.rocking && p_.rock_v_cap > 0.0) {vt = std::min(vt, p_.rock_v_cap);}
  if (std::abs(w_prev_) > 0.1) {
    vt = std::min(vt, std::max(p_.speed.v_min, p_.speed.a_lat / std::abs(w_prev_)));
  }
  double v = std::max(std::min(p_.speed.v_min, vt), std::min(vt, v_prev_ + p_.a_acc * dt));
  v = std::max(v, v_prev_ - p_.a_brake * dt);

  // steering: pivot on the spot when the target is far off the heading (hysteresis)
  const double alpha = std::atan2(tgt.y, tgt.x);
  if (std::abs(alpha) > p_.spin_alpha_deg * kDeg) {
    pivoting_ = true;
  } else if (std::abs(alpha) < p_.corner_align_deg * kDeg) {
    pivoting_ = false;
  }
  double w;
  if (pivoting_) {
    v = std::min(v, p_.corner_pivot_v);
    w = std::clamp(p_.spin_gain * alpha, -p_.corner_pivot_w, p_.corner_pivot_w);
  } else {
    const double d2 = std::max(1e-4, tgt.x * tgt.x + tgt.y * tgt.y);
    w = 2.0 * v * tgt.y / d2;
  }
  w = std::clamp(w, -p_.omega_max, p_.omega_max);
  if (p_.yaw_acc_max > 0.0) {
    // yaw-rate limit (spec 7): the body follows a yaw-rate step at only ~2.2 rad/s^2 (Gazebo), so
    // an unlimited command overshoots the heading. Braking cap: it can still stop turning when it
    // faces the target. Then the slew limit from the last output.
    const double cap = std::sqrt(2.0 * p_.yaw_acc_max * std::abs(alpha));
    w = slew(std::clamp(w, -cap, cap), dt);
  }

  if (std::abs(w) > 0.05) {
    last_turn_ = w > 0.0 ? 1.0 : -1.0;
    turned_ = true;
  }
  if (rp.size() >= 3) {            // turn at the far end of the path: search side before any turn
    const Pt & a = rp[rp.size() - 3];
    const Pt & b = rp[rp.size() - 2];
    const Pt & e = rp.back();
    const double dh = wrap(std::atan2(e.y - b.y, e.x - b.x) - std::atan2(b.y - a.y, b.x - a.x));
    if (std::abs(dh) > 0.3) {end_turn_ = dh > 0.0 ? 1.0 : -1.0;}
  }
  if (next == State::Predict) {predict_dist_ += v * dt;}
  if (next == State::Track) {v_prev_track_ = v;}
  v_prev_ = v;
  w_prev_ = w;
  state_ = next;

  c.v = v;
  c.w = w;
  c.state = next;
  c.v_env = sr.v_env;
  c.v_vertex = sr.v_vertex;
  c.planner_limit = si.planner_limit;
  c.conf_target = conf[ti];
  c.spinning = pivoting_;
  c.target = tgt;
  return c;
}
}  // namespace line_follower_control::local
```

`CMakeLists.txt`: `local_control`에 `src/local/tracker.cpp` 추가.

- [ ] **Step 4: 통과 확인**

Run: `lab "$CB --packages-select line_follower_control && export ROS_DOMAIN_ID=78 && $CT --packages-select line_follower_control --ctest-args -R test_local && $CR" 2>&1 | tail -8`
Expected: `test_local_*` 4개 실행 파일 모두 PASS(`test_local_tracker` 12개: 기존 7 + 각속도 제한 4 + 코너 미리보기 1). 하나라도 실패하면 시험 값을 바꾸지 말고 구현과 spec 5–7장을 대조해 원인을 찾는다(superpowers:systematic-debugging).

- [ ] **Step 5: Commit**

```bash
git add src/line_follower_control/CMakeLists.txt src/line_follower_control/include/line_follower_control/local/tracker.hpp \
        src/line_follower_control/src/local/tracker.cpp src/line_follower_control/test/test_local_tracker.cpp
git commit -m "control: tracker state machine (track/hold/predict/lost), pursuit with pivot, yaw-rate limit, finish, search" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 5: ROS 노드 + 정책 시험

**Files:**
- Create: `src/line_follower_control/include/line_follower_control/local/local_path_controller_node.hpp`
- Create: `src/line_follower_control/src/local/local_path_controller_node.cpp`
- Create: `src/line_follower_control/src/local_path_controller_main.cpp`
- Create: `src/line_follower_control/test/test_local_controller_node.cpp`
- Modify: `src/line_follower_control/CMakeLists.txt`, `src/line_follower_control/package.xml`
- Modify: `src/line_follower_tests/test/test_static_policy.py:36-42`

**Interfaces:**
- Consumes: Task 1–4(Task 2 `DeadReckoner`: 노드가 `/imu`와 `/odom`을 넣고 O 자세를 `PoseHistory`에 쌓는다. Task 4 `TrackerParams`의 `yaw_acc_max`, `corner_ld_shrink`).
- Produces: 실행 파일 `line_follower_control/local_path_controller`(노드 이름 `local_path_controller`). 구독 `/odom`(SensorDataQoS), `/imu`(sensor_msgs/msg/Imu, SensorDataQoS, 이미 bridge됨·R1 허용), `/lf/pose`·`/lf/local_path`·`/lf/path`(reliable, depth 10). 발행 `/cmd_vel`(Twist), `/lf/control/status`(std_msgs/String, 10 Hz). 파라미터: Task 4 `TrackerParams` 필드 이름 그대로(`hill_pitch_deg`, `memory_conf`, `step` 제외, `yaw_acc_max`(double)와 `corner_ld_shrink`(bool) 포함) + `control_rate_hz`, `test_drop_period_s`, `test_drop_len_s`. 공개 메서드 `State state() const`, `bool imu_heading() const`(방향이 지금 `/imu`에서 오면 true: 첫 `/imu` 전과 IMU가 끊긴 동안은 false). 로그: `local_path_controller up (... yaw_acc_max .., corner_ld_shrink ..)`, `no /imu yet: heading from /odom until it arrives`(첫 `/imu` 전 `/odom`이 오면 한 번), `imu stale, heading from odom`(`DeadReckoner::imu_stale()`이 처음 참이 될 때 한 번), `state A -> B (...)`, `reached finish, stopping (driven X m)`(X: `/lf/pose`의 `travel`, 소수 둘째 자리. Python `node_core`가 같은 로그에 쓰는 `self.travel`과 같은 값이다), `tick period p50 .. ms p95 .. ms`.

- [ ] **Step 1: 실패하는 시험** — `test/test_local_controller_node.cpp`

```cpp
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "line_follower_control/local/local_path_controller_node.hpp"
#include "line_follower_interfaces/msg/local_path.hpp"
#include "line_follower_interfaces/msg/path_point.hpp"

using line_follower_control::local::LocalPathControllerNode;
using line_follower_control::local::State;
using line_follower_interfaces::msg::LocalPath;
using line_follower_interfaces::msg::PathPoint;

TEST(LocalPathControllerNode, DrivesOnALocalPathAndStopsWhenItStops)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"t_stale", 0.1}, {"t_lost", 0.3}});
  auto ctrl = std::make_shared<LocalPathControllerNode>(opts);
  auto io = std::make_shared<rclcpp::Node>("local_controller_test_io");
  auto odom = io->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
  auto imu = io->create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
  auto local = io->create_publisher<LocalPath>("/lf/local_path", rclcpp::QoS(10).reliable());
  double v = -1.0;
  auto sub = io->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", 10, [&v](geometry_msgs::msg::Twist::ConstSharedPtr m) {v = m->linear.x;});
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(ctrl);
  ex.add_node(io);
  auto run = [&](double seconds, bool feed) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
      while (std::chrono::steady_clock::now() < end) {
        sensor_msgs::msg::Imu u;                 // heading source of frame O (spec 3.1)
        u.header.stamp = io->now();
        u.orientation.w = 1.0;
        imu->publish(u);
        nav_msgs::msg::Odometry o;
        o.header.stamp = io->now();
        o.pose.pose.orientation.w = 1.0;
        odom->publish(o);
        if (feed) {
          LocalPath lp;
          lp.header.stamp = io->now();
          for (int i = 1; i <= 23; ++i) {
            PathPoint q;
            q.x = 0.02 * i;
            q.confidence = 1.0f;
            q.source = PathPoint::SOURCE_OBSERVED;
            lp.points.push_back(q);
          }
          lp.speed_limit = 0.25f;
          local->publish(lp);
        }
        ex.spin_some(std::chrono::milliseconds(10));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    };
  run(1.5, true);
  EXPECT_GT(v, 0.05);
  EXPECT_LE(v, 0.25 + 1e-6);                     // judge's speed_limit is respected
  EXPECT_EQ(ctrl->state(), State::Track);
  EXPECT_TRUE(ctrl->imu_heading());              // heading from /imu, not the /odom fallback
  run(1.5, false);
  EXPECT_NEAR(v, 0.0, 1e-9);                     // LOST: braked to a stop, now turning to search
  EXPECT_EQ(ctrl->state(), State::Lost);
  rclcpp::shutdown();
}
```

`CMakeLists.txt` 시험 블록에 추가:

```cmake
  ament_add_gtest(test_local_controller_node test/test_local_controller_node.cpp)
  target_link_libraries(test_local_controller_node local_controller_node_lib)
```

`src/line_follower_tests/test/test_static_policy.py`의 `test_only_safety_guard_publishes_cmd_vel`를 아래로 바꾼다(정책 변경, spec 9장·13장):

```python
def test_cmd_vel_cpp_publishers_are_known():
    # C++ nodes allowed to publish /cmd_vel: the old pipeline's safety_guard and the local path
    # controller (docs/superpowers/specs/2026-12-02-local-path-control-design.md). The Python
    # follower_node publishes /cmd_vel itself in control:=python mode (only .cpp is scanned here).
    publishers = [
        p.relative_to(WS) for p in _files()
        if p.suffix == '.cpp' and re.search(r'create_publisher<[^>]*Twist>\(\s*"/cmd_vel"',
                                            p.read_text())
    ]
    assert sorted(p.name for p in publishers) == ['local_path_controller_node.cpp', 'safety_guard_node.cpp']
```

- [ ] **Step 2: 실패 확인**

Run: `lab "$CB --packages-select line_follower_control" 2>&1 | tail -5; python3 -m pytest -q src/line_follower_tests/test/test_static_policy.py`
Expected: 빌드 FAIL(노드 헤더 없음), 정책 시험 FAIL(`['safety_guard_node.cpp']`만 있음).

- [ ] **Step 3: 구현** — `include/line_follower_control/local/local_path_controller_node.hpp`

```cpp
#pragma once

#include <chrono>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

#include "line_follower_control/local/tracker.hpp"
#include "line_follower_interfaces/msg/lf_pose.hpp"
#include "line_follower_interfaces/msg/line_path.hpp"
#include "line_follower_interfaces/msg/local_path.hpp"

namespace line_follower_control::local
{
// /odom + /imu + /lf/pose + /lf/local_path + /lf/path -> /cmd_vel
// (docs/superpowers/specs/2026-12-02-local-path-control-design.md)
class LocalPathControllerNode : public rclcpp::Node
{
public:
  explicit LocalPathControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  void publish_stop();
  State state() const {return tracker_.state();}
  // false: heading from /odom (before the first /imu, or while /imu is stale)
  bool imu_heading() const {return dr_.imu_seen() && !dr_.imu_stale();}

private:
  double seconds(const builtin_interfaces::msg::Time & t);
  bool dropping(double now) const;
  void on_odom(const nav_msgs::msg::Odometry & m);
  void on_imu(const sensor_msgs::msg::Imu & m);
  void on_pose(const line_follower_interfaces::msg::LfPose & m);
  void on_local(const line_follower_interfaces::msg::LocalPath & m);
  void on_line(const line_follower_interfaces::msg::LinePath & m);
  void on_tick();
  void report_timing();

  TrackerParams params_;
  Tracker tracker_;
  DeadReckoner dr_;
  PoseHistory hist_;
  PathBuffer buf_;
  double pitch_f_{0.0};
  bool rocking_{false};
  double travel_{0.0};                                  // /lf/pose travel (finish log)
  bool warned_no_imu_{false};
  bool warned_imu_stale_{false};
  double drop_period_{0.0};
  double drop_len_{0.0};
  double t_first_{-1.0};
  State last_state_{State::Wait};
  double last_status_{-1.0};
  std::vector<double> periods_ms_;
  std::chrono::steady_clock::time_point last_tick_{};
  std::chrono::steady_clock::time_point last_report_{};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<line_follower_interfaces::msg::LfPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<line_follower_interfaces::msg::LocalPath>::SharedPtr local_sub_;
  rclcpp::Subscription<line_follower_interfaces::msg::LinePath>::SharedPtr line_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace line_follower_control::local
```

`src/local/local_path_controller_node.cpp`

```cpp
#include "line_follower_control/local/local_path_controller_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>

namespace line_follower_control::local
{
namespace
{
TrackerParams declare_params(rclcpp::Node & n)
{
  TrackerParams p;
  auto d = [&n](const std::string & name, double v) {return n.declare_parameter(name, v);};
  SpeedParams & s = p.speed;
  s.v_straight = d("v_straight", s.v_straight);
  s.v_min = d("v_min", s.v_min);
  s.a_dec = d("a_dec", s.a_dec);
  s.a_lat = d("a_lat", s.a_lat);
  s.brake_margin = d("brake_margin", s.brake_margin);
  s.corner_turn_deg = d("corner_turn_deg", s.corner_turn_deg);
  s.corner_win = d("corner_win", s.corner_win);
  s.corner_brake_reach = d("corner_brake_reach", s.corner_brake_reach);
  s.corner_approach_v = d("corner_approach_v", s.corner_approach_v);
  s.corner_slow_dist = d("corner_slow_dist", s.corner_slow_dist);
  s.v_memory = d("v_memory", s.v_memory);
  p.a_acc = d("a_acc", p.a_acc);
  p.a_brake = d("a_brake", p.a_brake);
  p.omega_max = d("omega_max", p.omega_max);
  p.yaw_acc_max = d("yaw_acc_max", p.yaw_acc_max);
  p.lookahead_min = d("lookahead_min", p.lookahead_min);
  p.lookahead_gain = d("lookahead_gain", p.lookahead_gain);
  p.corner_ld_min = d("corner_ld_min", p.corner_ld_min);
  p.corner_ld_shrink = n.declare_parameter("corner_ld_shrink", p.corner_ld_shrink);
  p.spin_alpha_deg = d("spin_alpha_deg", p.spin_alpha_deg);
  p.corner_align_deg = d("corner_align_deg", p.corner_align_deg);
  p.spin_gain = d("spin_gain", p.spin_gain);
  p.corner_pivot_w = d("corner_pivot_w", p.corner_pivot_w);
  p.corner_pivot_v = d("corner_pivot_v", p.corner_pivot_v);
  p.conf_usable = d("conf_usable", p.conf_usable);
  p.v_predict = d("v_predict", p.v_predict);
  p.predict_max_dist = d("predict_max_dist", p.predict_max_dist);
  p.t_stale = d("t_stale", p.t_stale);
  p.t_lost = d("t_lost", p.t_lost);
  p.min_usable_len = d("min_usable_len", p.min_usable_len);
  p.use_planner_limit = n.declare_parameter("use_planner_limit", p.use_planner_limit);
  p.v_hill = d("v_hill", p.v_hill);
  p.rock_v_cap = d("rock_v_cap", p.rock_v_cap);
  p.start_hold_s = d("start_hold_s", p.start_hold_s);
  p.finish_radius = d("finish_radius", p.finish_radius);
  p.search_w = d("search_w", p.search_w);
  p.search_creep = d("search_creep", p.search_creep);
  return p;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

LocalPathControllerNode::LocalPathControllerNode(const rclcpp::NodeOptions & options)
: Node("local_path_controller", options), params_(declare_params(*this)), tracker_(params_)
{
  const double rate = declare_parameter("control_rate_hz", 100.0);
  drop_period_ = declare_parameter("test_drop_period_s", 0.0);
  drop_len_ = declare_parameter("test_drop_len_s", 0.0);
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  status_pub_ = create_publisher<std_msgs::msg::String>("/lf/control/status", 10);
  const auto reliable = rclcpp::QoS(10).reliable();
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/imu", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});
  pose_sub_ = create_subscription<line_follower_interfaces::msg::LfPose>(
    "/lf/pose", reliable,
    [this](line_follower_interfaces::msg::LfPose::ConstSharedPtr m) {on_pose(*m);});
  local_sub_ = create_subscription<line_follower_interfaces::msg::LocalPath>(
    "/lf/local_path", reliable,
    [this](line_follower_interfaces::msg::LocalPath::ConstSharedPtr m) {on_local(*m);});
  line_sub_ = create_subscription<line_follower_interfaces::msg::LinePath>(
    "/lf/path", reliable,
    [this](line_follower_interfaces::msg::LinePath::ConstSharedPtr m) {on_line(*m);});
  timer_ = create_timer(
    std::chrono::duration<double>(1.0 / std::max(1.0, rate)), [this]() {on_tick();});
  RCLCPP_INFO(
    get_logger(), "local_path_controller up (%.0f Hz, v_straight %.2f, a_dec %.2f, t_stale %.2f, "
    "t_lost %.2f, yaw_acc_max %.2f, corner_ld_shrink %d)%s", rate, params_.speed.v_straight,
    params_.speed.a_dec, params_.t_stale, params_.t_lost, params_.yaw_acc_max,
    params_.corner_ld_shrink ? 1 : 0, drop_period_ > 0.0 ? " STALL INJECTION ON" : "");
}

void LocalPathControllerNode::publish_stop() {cmd_pub_->publish(geometry_msgs::msg::Twist());}

double LocalPathControllerNode::seconds(const builtin_interfaces::msg::Time & t)
{
  const double s = t.sec + t.nanosec * 1e-9;
  return s > 0.0 ? s : now().seconds();
}

bool LocalPathControllerNode::dropping(double now) const
{
  if (drop_period_ <= 0.0 || drop_len_ <= 0.0 || t_first_ < 0.0) {return false;}
  return std::fmod(now - t_first_, drop_period_) >= drop_period_ - drop_len_;
}

void LocalPathControllerNode::on_odom(const nav_msgs::msg::Odometry & m)
{
  // frame O (spec 3.1): IMU heading, position from the odom forward speed (DeadReckoner)
  const double t = seconds(m.header.stamp);
  if (t_first_ < 0.0) {t_first_ = t;}
  if (!dr_.imu_seen() && !warned_no_imu_) {
    warned_no_imu_ = true;
    RCLCPP_WARN(get_logger(), "no /imu yet: heading from /odom until it arrives");
  }
  const double v = m.twist.twist.linear.x;
  const Pose2 o = dr_.on_odom(
    t, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation), v,
    m.twist.twist.angular.z);
  if (dr_.imu_stale() && !warned_imu_stale_) {
    warned_imu_stale_ = true;
    RCLCPP_WARN(get_logger(), "imu stale, heading from odom");
  }
  hist_.add(t, o, v, dr_.yaw_rate());
}

void LocalPathControllerNode::on_imu(const sensor_msgs::msg::Imu & m)
{
  dr_.on_imu(seconds(m.header.stamp), yaw_of(m.orientation), m.angular_velocity.z);
}

void LocalPathControllerNode::on_pose(const line_follower_interfaces::msg::LfPose & m)
{
  const double t = seconds(m.header.stamp);
  if (dropping(t) || hist_.empty()) {return;}
  buf_.set_anchor({m.x, m.y, m.yaw}, hist_.at(t));
  pitch_f_ = m.pitch_f;
  rocking_ = m.rocking;
  travel_ = m.travel;
}

void LocalPathControllerNode::on_local(const line_follower_interfaces::msg::LocalPath & m)
{
  const double t = seconds(m.header.stamp);
  if (dropping(t) || hist_.empty()) {return;}
  std::vector<PathPoint> pts;
  pts.reserve(m.points.size());
  for (const auto & q : m.points) {pts.push_back({{q.x, q.y}, q.confidence});}
  buf_.set_local(t, hist_.at(t), pts, m.speed_limit);
}

void LocalPathControllerNode::on_line(const line_follower_interfaces::msg::LinePath & m)
{
  const double t = seconds(m.header.stamp);
  if (dropping(t)) {return;}
  std::vector<Pt> pts;
  pts.reserve(m.points.size());
  for (const auto & q : m.points) {pts.push_back({q.x, q.y});}
  std::optional<Pt> tp;
  if (m.has_t_point) {tp = Pt{m.t_point.x, m.t_point.y};}
  buf_.set_line_path(t, pts, end_state_from(m.end_state), tp);
}

void LocalPathControllerNode::on_tick()
{
  const auto wall = std::chrono::steady_clock::now();
  if (last_tick_.time_since_epoch().count() != 0) {
    periods_ms_.push_back(std::chrono::duration<double, std::milli>(wall - last_tick_).count());
  }
  last_tick_ = wall;
  if (hist_.empty()) {return;}
  const double t = now().seconds();
  const Command c = tracker_.tick({t, hist_.at(t), pitch_f_, rocking_}, buf_);
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = c.v;
  cmd.angular.z = c.w;
  cmd_pub_->publish(cmd);
  if (c.state != last_state_) {
    RCLCPP_INFO(
      get_logger(), "state %s -> %s (age %.2f s, usable %.2f m)", state_name(last_state_),
      state_name(c.state), c.age, c.usable_len);
    last_state_ = c.state;
  }
  if (c.finished_now) {
    RCLCPP_INFO(get_logger(), "reached finish, stopping (driven %.2f m)", travel_);
  }
  if (t - last_status_ >= 0.1 || t < last_status_) {
    last_status_ = t;
    char text[256];
    std::snprintf(
      text, sizeof(text),
      "state=%s v=%.3f w=%.3f env=%.3f vertex=%.3f plan=%.3f age=%.3f usable=%.2f conf=%.2f spin=%d",
      state_name(c.state), c.v, c.w, c.v_env, c.v_vertex, c.planner_limit, c.age, c.usable_len,
      c.conf_target, c.spinning ? 1 : 0);
    std_msgs::msg::String s;
    s.data = text;
    status_pub_->publish(s);
  }
  report_timing();
}

void LocalPathControllerNode::report_timing()
{
  const auto wall = std::chrono::steady_clock::now();
  if (last_report_.time_since_epoch().count() == 0) {
    last_report_ = wall;
    return;
  }
  if (wall - last_report_ < std::chrono::seconds(10) || periods_ms_.empty()) {return;}
  std::sort(periods_ms_.begin(), periods_ms_.end());
  const auto pct = [this](double q) {
      const auto i = static_cast<std::size_t>(q * static_cast<double>(periods_ms_.size()));
      return periods_ms_[std::min(periods_ms_.size() - 1, i)];
    };
  RCLCPP_INFO(
    get_logger(), "tick period p50 %.2f ms p95 %.2f ms max %.2f ms (n %zu)", pct(0.5), pct(0.95),
    periods_ms_.back(), periods_ms_.size());
  periods_ms_.clear();
  last_report_ = wall;
}
}  // namespace line_follower_control::local
```

`src/local_path_controller_main.cpp`

```cpp
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "line_follower_control/local/local_path_controller_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<line_follower_control::local::LocalPathControllerNode>();
  // stop the robot when the node goes down (Ctrl-C, launch shutdown), before the context closes
  rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
    [node]() {node->publish_stop();});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

`CMakeLists.txt` 변경:

```cmake
find_package(std_msgs REQUIRED)                       # find_package 줄들 아래에 추가
find_package(sensor_msgs REQUIRED)                    # /imu (heading of frame O)

add_library(local_controller_node_lib src/local/local_path_controller_node.cpp)
target_link_libraries(local_controller_node_lib
  local_control rclcpp::rclcpp ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${line_follower_interfaces_TARGETS})

add_executable(local_path_controller src/local_path_controller_main.cpp)
target_link_libraries(local_path_controller local_controller_node_lib)
```
`install(TARGETS control_core local_control ...)` 줄에 `local_controller_node_lib`를 더하고, `install(TARGETS motion_controller safety_guard DESTINATION ...)`를 `install(TARGETS motion_controller safety_guard local_path_controller DESTINATION lib/${PROJECT_NAME})`로 바꾼다.

`package.xml`: `<depend>nav_msgs</depend>` 아래에 `<depend>std_msgs</depend>`, `<depend>sensor_msgs</depend>` 추가. `<description>`에 "and local_path_controller (C++ control on judge's /lf/local_path)"를 덧붙인다.

- [ ] **Step 4: 통과 확인**

Run: `lab "$CB --packages-up-to line_follower_control && export ROS_DOMAIN_ID=78 && $CT --packages-select line_follower_control && $CR" 2>&1 | tail -10; python3 -m pytest -q src/line_follower_tests/test/test_static_policy.py`
Expected: `test_local_*` 5개 + 기존 `test_safety_policy` PASS, 정책 시험 4개 PASS. 시험 로그(`log_lab/latest_test`)에 `local_path_controller up (100 Hz, ..., yaw_acc_max 1.50, corner_ld_shrink 0)`이 있고, 시험이 `/imu`를 먼저 내므로 보통 `no /imu yet` 경고는 없다(있어도 실패는 아니다: `imu_heading()`이 1.5 s 안에 true가 되면 된다).

- [ ] **Step 5: Commit**

```bash
git add src/line_follower_control/CMakeLists.txt src/line_follower_control/package.xml \
        src/line_follower_control/include/line_follower_control/local/local_path_controller_node.hpp \
        src/line_follower_control/src/local/local_path_controller_node.cpp src/line_follower_control/src/local_path_controller_main.cpp \
        src/line_follower_control/test/test_local_controller_node.cpp src/line_follower_tests/test/test_static_policy.py
git commit -m "control: local_path_controller ROS node (IMU heading, 100 Hz, stall injection, tick timing log)" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 6: Python `control_external` 모드

**Files:**
- Create: `src/line_follower/line_follower/external_control.py`
- Create: `src/line_follower/test/test_external_control.py`
- Modify: `src/line_follower/line_follower/node_core.py` (`declare_follower_parameters`, `ControlLoop.control`)
- Modify: `src/line_follower/line_follower/follower_node.py`

**Interfaces:**
- Consumes: `split/codec.make_path(path, path_end, t_point)`, `split/common.{POSE_QOS, TOPIC_PATH, TOPIC_POSE, fill, pose_payload}`.
- Produces: 노드 파라미터 `control_external`(bool, 기본 False). `class ExternalControlLink(node)` 메서드 `on_cmd(Twist)`, `publish_pose(stamp)`, `publish_path()`. `FollowerNode.ext`(`ExternalControlLink` 또는 None).

- [ ] **Step 1: 실패하는 시험** — `src/line_follower/test/test_external_control.py`

```python
"""control_external: the C++ local_path_controller drives, follower_node feeds it (spec 9)."""
from types import SimpleNamespace

import pytest

pytest.importorskip('line_follower_interfaces.msg')

from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402

from line_follower.external_control import ExternalControlLink  # noqa: E402
from line_follower.node_core import ControlLoop, declare_follower_parameters  # noqa: E402


class Recorder:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class FakeNode:
    def __init__(self):
        self.pubs, self.subs = {}, {}
        self.pose = (1.0, 2.0, 0.5)
        self.travel, self.pitch_f, self.rocking = 3.0, 0.01, False
        self.path = [(1.0, 2.0), (1.1, 2.0)]
        self.path_end, self.t_point = 't', (1.1, 2.0)
        self.v_cmd = self.w_cmd = 0.0

    def create_publisher(self, typ, topic, qos):
        self.pubs[topic] = Recorder()
        return self.pubs[topic]

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=5)))


def test_pose_path_and_cmd():
    node = FakeNode()
    link = ExternalControlLink(node)
    link.publish_pose(Time(sec=4))
    pose = node.pubs['/lf/pose'].msgs[0]
    assert (pose.x, pose.yaw, pose.travel, pose.header.stamp.sec) == (1.0, 0.5, 3.0, 4)
    link.publish_path()
    path = node.pubs['/lf/path'].msgs[0]
    assert len(path.points) == 2 and path.end_state == 't' and path.has_t_point
    assert abs(path.t_point.x - 1.1) < 1e-12 and path.header.frame_id == 'odom'
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = 0.3, 0.5
    node.subs['/cmd_vel'](cmd)
    assert (node.v_cmd, node.w_cmd) == (0.3, 0.5)


def test_no_pose_yet_publishes_nothing():
    node = FakeNode()
    node.pose = None
    link = ExternalControlLink(node)
    link.publish_pose(Time(sec=1))
    assert node.pubs['/lf/pose'].msgs == []


class Loop(ControlLoop):
    def __init__(self, external):
        self.external = external
        self.pose = (0.0, 0.0, 0.0)
        self.path = [(0.1, 0.0), (0.2, 0.0)]
        self.pruned = 0
        self.cmd_pub = Recorder()

    def get_parameter(self, name):
        assert name == 'control_external'
        return SimpleNamespace(value=self.external)

    def prune(self):
        self.pruned += 1


def test_control_external_only_prunes():
    loop = Loop(True)
    loop.control()
    assert loop.pruned == 1 and loop.cmd_pub.msgs == []


def test_control_internal_keeps_the_old_path():
    loop = Loop(False)
    loop.pose = None                     # the old control() returns at once without a pose
    loop.control()
    assert loop.pruned == 0 and loop.cmd_pub.msgs == []


def test_parameter_declared_off_by_default():
    declared = {}
    node = SimpleNamespace(declare_parameter=lambda name, value=None, *a, **k: declared.setdefault(name, value))
    declare_follower_parameters(node)
    assert declared['control_external'] is False
```

- [ ] **Step 2: 실패 확인**

Run: `lab "PYTHONPATH=src/line_follower python3 -m pytest -q src/line_follower/test/test_external_control.py" 2>&1 | tail -5`
Expected: FAIL — `ModuleNotFoundError: line_follower.external_control`.

- [ ] **Step 3: 구현**

`src/line_follower/line_follower/external_control.py`

```python
"""control_external: the C++ local_path_controller (package line_follower_control) drives.

follower_node then publishes what that controller needs besides judge's /lf/local_path:
/lf/pose (LfPose, on every /odom) and /lf/path (LinePath: end state + finish T, after every replan),
and follows /cmd_vel for pose_at's extrapolation (as split/perception_node does).
docs/superpowers/specs/2026-12-02-local-path-control-design.md, section 9.
"""
from geometry_msgs.msg import Twist
from line_follower_interfaces.msg import LfPose, LinePath

from .split import codec
from .split.common import POSE_QOS, TOPIC_PATH, TOPIC_POSE, fill, pose_payload


class ExternalControlLink:
    def __init__(self, node):
        self.node = node
        self.pose_pub = node.create_publisher(LfPose, TOPIC_POSE, POSE_QOS)
        self.path_pub = node.create_publisher(LinePath, TOPIC_PATH, POSE_QOS)
        node.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)

    def on_cmd(self, msg):
        self.node.v_cmd, self.node.w_cmd = msg.linear.x, msg.angular.z

    def publish_pose(self, stamp):
        if self.node.pose is None:
            return
        out = LfPose()
        out.header.stamp = stamp
        out.header.frame_id = 'odom'
        self.pose_pub.publish(fill(out, pose_payload(self.node)))

    def publish_path(self):
        node = self.node
        out = LinePath()
        out.header.stamp = node.get_clock().now().to_msg()
        out.header.frame_id = 'odom'
        self.path_pub.publish(fill(out, codec.make_path(node.path, node.path_end, node.t_point)))
```

`node_core.py` — `declare_follower_parameters`에서 `node.declare_parameter('planner', 'rule')` 줄 바로 아래에 추가:

```python
    node.declare_parameter('control_external', False)   # True: the C++ local_path_controller drives; this node publishes /lf/pose + /lf/path and no /cmd_vel
```

`node_core.py` — `ControlLoop.control()` 맨 앞(현재 `if self.pose is None:` 위)에 추가:

```python
        if self.get_parameter('control_external').value:
            # the C++ local_path_controller drives (external_control.py): keep the path pruned
            # for planning, publish nothing on /cmd_vel
            if self.pose is not None and self.path:
                self.prune()
            return
```

`follower_node.py` 변경:
1. 클래스 본문 맨 위(`def __init__` 위)에 `ext = None   # ExternalControlLink when control_external` 추가.
2. `self.controller = make_controller(...)` 줄 아래에 추가:

```python
        if self.get_parameter('control_external').value:
            from .external_control import ExternalControlLink
            self.ext = ExternalControlLink(self)
```
3. 시작 로그를 다음으로 바꾼다:

```python
        self.get_logger().info(
            f"line follower started (perception={self.get_parameter('perception').value}, "
            f"controller={'external C++ local_path_controller' if self.ext else self.get_parameter('controller').value})")
```
4. `replan()`을 다음으로 바꾸고, 바로 아래에 `on_odom()`을 추가:

```python
    def replan(self):
        self.planner.replan()           # dev tools (oracle, shadow logger) override this hook
        if self.ext is not None:
            self.ext.publish_path()

    def on_odom(self, msg):
        super().on_odom(msg)
        if self.ext is not None:
            self.ext.publish_pose(msg.header.stamp)
```
5. `main()`의 `spin(...)`을 다음으로 바꾼다(외부 제어일 때 종료 0 Twist는 C++ 노드가 낸다):

```python
    stop = () if node.ext is not None else (lambda: node.cmd_pub.publish(Twist()),)
    spin(node, (*stop, lambda: node.perception_stage.log.flush()))
```

- [ ] **Step 4: 통과 + 회귀 확인**

Run: `lab "$CB --packages-select line_follower && PYTHONPATH=src/line_follower python3 -m pytest -q src/line_follower/test" 2>&1 | tail -5`
Expected: `test_external_control.py` 5개 PASS. 전체 실패 수가 Task 1 Step 1 기준선보다 늘지 않는다.

- [ ] **Step 5: Commit**

```bash
git add src/line_follower/line_follower/external_control.py src/line_follower/test/test_external_control.py \
        src/line_follower/line_follower/node_core.py src/line_follower/line_follower/follower_node.py
git commit -m "follower_node: control_external mode feeds the C++ controller (/lf/pose, /lf/path, no /cmd_vel)" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 7: launch · 설정 · 제출 Dockerfile · bench 연결 + 스모크 주행

**Files:**
- Create: `src/line_follower/config/local_cpp.yaml`
- Modify: `src/line_follower/launch/line_follower.launch.py`, `split.launch.py`, `robot.launch.py`
- Modify: `src/line_follower/package.xml`, `src/line_follower/Dockerfile.submission`
- Modify: `experiments/user_base/run_user.py`
- Create: `experiments/user_base/cpp_control.py`, `experiments/user_base/test_cpp_control.py`
- Create: `experiments/oracle/run_oracle_local.py`(개발 전용, 제출 제외: 정답을 읽는다)
- Create: `experiments/control/bench.sh`, `experiments/control/compare.py`, `experiments/control/test_compare.py`
- Add: `experiments/control/render_compare.py`(이미 worktree에 있음: 2026-12-02 좌우 분할 영상 도구)

**Interfaces:**
- Consumes: Task 5 실행 파일(파라미터 `yaw_acc_max`, `corner_ld_shrink` 포함, 구독 `/imu`), Task 6 `control_external`(`FollowerNode.ext`, `ExternalControlLink.publish_path()`), 기존 `experiments/oracle/run_oracle.py`(`OracleNode`, `PKG`, `exit_with_parent`, `main(node_class)`), `JudgePlanner.publish_local_path()`·`last_local`(`planning/judge.py:150`, 고치지 않음).
- Produces: `ros2 launch line_follower line_follower.launch.py control:=cpp`, `split.launch.py control:=cpp`, `robot.launch.py control:=cpp`. bench 프로파일 인자 `--params-file /ws/src/line_follower/config/local_cpp.yaml`(+ `-p local_path_controller:<name>:=<value>`). `experiments/control/bench.sh <out> <repeat> <map...>`(env `JOBS` ≤ 7, `LF_PARAMS`, `PROFILES`, `FOLLOWER`), `compare.py <out...> --a --b`(McNemar, Fisher, `wilcoxon(diffs)` 진행 거리), `cpp_control.CppController(extra, default_params)`(`.proc`, `.stop()`), `experiments/oracle/run_oracle_local.py`(`OracleLocalNode`: oracle 점은 모두 본 점(1.0), 로그 `ORACLE /lf/local_path published (N points, M observed)`).

- [ ] **Step 1: 실패하는 시험** — `experiments/control/test_compare.py`

```python
from importlib import util
from pathlib import Path

spec = util.spec_from_file_location('compare', Path(__file__).with_name('compare.py'))
compare = util.module_from_spec(spec)
spec.loader.exec_module(compare)


def test_mcnemar_and_fisher():
    assert abs(compare.mcnemar(0, 5) - 0.0625) < 1e-12
    assert compare.mcnemar(0, 0) == 1.0
    assert abs(compare.fisher(10, 10, 0, 10) - 1.0825e-5) < 1e-8
    assert compare.fisher(5, 10, 5, 10) == 1.0


def test_wilcoxon_signed_rank():
    assert abs(compare.wilcoxon([1, 2, 3, 4, 5]) - 0.0625) < 1e-12
    assert abs(compare.wilcoxon([-1, 2, 3, 4, 5, 6]) - 0.0625) < 1e-12
    assert abs(compare.wilcoxon([1, 1, -1, 2]) - 0.5) < 1e-12           # ties: mean ranks, exact
    assert abs(compare.wilcoxon([0.5, -0.2, 1.3, 2.0, -0.1, 0.7, 0.9, 1.1, -0.4, 0.3]) - 0.037109375) < 1e-12
    assert compare.wilcoxon([0.0, 0.0]) == 1.0                           # equal progress: no evidence


def test_pairs_from_results_csv(tmp_path):
    head = 'name,map,profile,complete,progress_m,sim_sec,lap_sec,lat_mean\n'
    rows = ['01_01,m,judge_py,True,15.7,80,65,0.01', '01_02,m,judge_cpp,True,15.7,70,55,0.012',
            '02_01,m,judge_py,False,6.0,40,,0.02', '02_02,m,judge_cpp,True,15.7,72,57,0.011']
    (tmp_path / 'results.csv').write_text(head + '\n'.join(rows) + '\n')
    runs = compare.load([str(tmp_path)])
    assert len(runs) == 2 and set(runs[(str(tmp_path), '02')]) == {'judge_py', 'judge_cpp'}
```

Run: `python3 -m pytest -q experiments/control/test_compare.py`
Expected: FAIL — `compare.py` 없음.

- [ ] **Step 2: `experiments/control/compare.py` 작성**

```python
#!/usr/bin/env python3
"""Paired comparison of two bench profiles from results.csv (control part).

  python3 experiments/control/compare.py out/lpc_jd12 --a judge_py --b judge_cpp

Pairs runs by map number (bench names runs <map#>_<profile#>; a map listed twice gets two
numbers). Prints completions, exact McNemar p on the discordant pairs, two-sided Fisher p on the
2x2 completion table (AGENTS.md 7), exact Wilcoxon signed-rank p on the paired progress
(b - a), mean progress, mean speed (progress / sim time, the same startup in both), lap time over
pairs both completed, and mean lateral error.
"""
import argparse
import csv
from collections import defaultdict
from math import comb
from pathlib import Path


def mcnemar(a_only, b_only):
    m = a_only + b_only
    if m == 0:
        return 1.0
    k = min(a_only, b_only)
    return min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m)


def fisher(a_ok, a_n, b_ok, b_n):
    """Two-sided Fisher exact p for completions a_ok/a_n vs b_ok/b_n."""
    ok, n = a_ok + b_ok, a_n + b_n

    def prob(x):
        return comb(a_n, x) * comb(b_n, ok - x) / comb(n, ok)
    p0 = prob(a_ok)
    lo, hi = max(0, ok - b_n), min(a_n, ok)
    return min(1.0, sum(prob(x) for x in range(lo, hi + 1) if prob(x) <= p0 * (1 + 1e-9)))


def wilcoxon(diffs):
    """Two-sided exact Wilcoxon signed-rank p for paired differences: zeros dropped, ties get
    their mean rank, exact permutation distribution of the (doubled, integer) ranks."""
    d = [x for x in diffs if x != 0]
    n = len(d)
    if n == 0:
        return 1.0
    order = sorted(range(n), key=lambda i: abs(d[i]))
    rank2 = [0] * n                 # doubled ranks: integers even with ties
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(d[order[j + 1]]) == abs(d[order[i]]):
            j += 1
        for k in range(i, j + 1):
            rank2[order[k]] = i + j + 2
        i = j + 1
    w = sum(r for r, x in zip(rank2, d) if x > 0)
    count = [1] + [0] * sum(rank2)  # count[s]: sign patterns whose positive doubled ranks sum to s
    for r in rank2:
        for s in range(len(count) - 1, r - 1, -1):
            count[s] += count[s - r]
    lo, hi = sum(count[:w + 1]) / 2 ** n, sum(count[w:]) / 2 ** n
    return min(1.0, 2 * min(lo, hi))


def load(folders):
    runs = defaultdict(dict)        # (folder, map#) -> profile -> row
    for folder in folders:
        with open(Path(folder) / 'results.csv') as f:
            for row in csv.DictReader(f):
                runs[(folder, row['name'].split('_')[0])][row['profile']] = row
    return runs


def num(row, key):
    try:
        return float(row[key])
    except (KeyError, TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folders', nargs='+')
    ap.add_argument('--a', default='judge_py')
    ap.add_argument('--b', default='judge_cpp')
    args = ap.parse_args()
    pairs = [(v[args.a], v[args.b]) for v in load(args.folders).values() if args.a in v and args.b in v]
    if not pairs:
        raise SystemExit('no pairs found')

    def ok(row):
        return row['complete'] == 'True'
    n = len(pairs)
    a_ok, b_ok = sum(ok(a) for a, _ in pairs), sum(ok(b) for _, b in pairs)
    a_only = sum(ok(a) and not ok(b) for a, b in pairs)
    b_only = sum(ok(b) and not ok(a) for a, b in pairs)
    diffs = [(num(b, 'progress_m') or 0.0) - (num(a, 'progress_m') or 0.0) for a, b in pairs]
    print(f'{n} pairs: {args.a} {a_ok}/{n}, {args.b} {b_ok}/{n}; only {args.a} {a_only}, only {args.b} {b_only}; '
          f'McNemar p = {mcnemar(a_only, b_only):.3f}, Fisher p = {fisher(a_ok, n, b_ok, n):.3f}, '
          f'progress Wilcoxon p = {wilcoxon(diffs):.3f}')
    for name, idx in ((args.a, 0), (args.b, 1)):
        rows = [p[idx] for p in pairs]
        prog = [num(r, 'progress_m') or 0.0 for r in rows]
        speed = [num(r, 'progress_m') / num(r, 'sim_sec') for r in rows if num(r, 'sim_sec')]
        lat = [num(r, 'lat_mean') for r in rows if num(r, 'lat_mean') is not None]
        print(f'{name:12s} progress {sum(prog) / n:6.2f} m  speed {sum(speed) / max(1, len(speed)):.3f} m/s  '
              f'lat_mean {100 * sum(lat) / max(1, len(lat)):.2f} cm')
    both = [(num(a, 'lap_sec'), num(b, 'lap_sec')) for a, b in pairs if ok(a) and ok(b)]
    both = [(x, y) for x, y in both if x and y]
    if both:
        print(f'lap (both completed, {len(both)} pairs): {args.a} {sum(x for x, _ in both) / len(both):.1f} s, '
              f'{args.b} {sum(y for _, y in both) / len(both):.1f} s')


if __name__ == '__main__':
    main()
```

Run: `python3 -m pytest -q experiments/control/test_compare.py`
Expected: PASS (3개).

- [ ] **Step 3: 설정 오버레이** — `src/line_follower/config/local_cpp.yaml`

```yaml
# C++ local path controller overlay (docs/superpowers/specs/2026-12-02-local-path-control-design.md).
# Applied ON TOP of rule.yaml / robot.yaml: `control:=cpp` in the launch files adds it.
# Every local_path_controller parameter is listed, with a float value: in split mode rule.yaml's
# follower_node section reaches this node through /** and the node-specific value must win (an
# integer there would also clash with the double parameter type).
follower_node:
  ros__parameters:
    planner: judge            # judge publishes /lf/local_path
    control_external: true    # follower_node: /lf/pose + /lf/path, no /cmd_vel
    v_max: 0.6                # only used by judge's speed_limit in this mode (judge.py:163)
local_path_controller:
  ros__parameters:
    control_rate_hz: 100.0
    v_straight: 0.6
    v_min: 0.06
    a_acc: 0.6
    a_dec: 0.3
    a_brake: 0.8
    a_lat: 0.25
    brake_margin: 0.10
    omega_max: 3.0
    yaw_acc_max: 1.5          # yaw-rate limit [rad/s^2] (spec 7), 0.0 = off
    lookahead_min: 0.10
    lookahead_gain: 0.30
    corner_turn_deg: 50.0
    corner_win: 0.06
    corner_brake_reach: 0.6
    corner_approach_v: 0.06
    corner_slow_dist: 0.12
    corner_ld_min: 0.03
    corner_ld_shrink: false   # look-ahead shrink to the vertex distance (spec 7), off by default
    spin_alpha_deg: 60.0
    corner_align_deg: 20.0
    spin_gain: 2.5
    corner_pivot_w: 1.0
    corner_pivot_v: 0.0
    conf_usable: 0.5
    v_memory: 0.18
    v_predict: 0.10
    predict_max_dist: 0.45
    t_stale: 0.15
    t_lost: 1.0
    min_usable_len: 0.05
    use_planner_limit: true
    v_hill: 0.30
    rock_v_cap: 0.0
    start_hold_s: 0.0
    finish_radius: 0.15
    search_w: 0.8
    search_creep: 0.0
    test_drop_period_s: 0.0
    test_drop_len_s: 0.0
```

- [ ] **Step 4: `line_follower.launch.py`** — 파일 전체를 다음으로 바꾼다

```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('line_follower')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world = os.path.join(pkg, 'worlds', 'line_track.sdf')
    local_cpp = os.path.join(pkg, 'config', 'local_cpp.yaml')

    gui = LaunchConfiguration('gui')
    delay = LaunchConfiguration('start_delay')
    params = LaunchConfiguration('params')
    cpp = IfCondition(PythonExpression(["'", LaunchConfiguration('control'), "' == 'cpp'"]))
    python = UnlessCondition(PythonExpression(["'", LaunchConfiguration('control'), "' == 'cpp'"]))
    gz_args = PythonExpression([
        "'-r -v 2 ' + ('' if '", gui, "' == 'true' else '-s --headless-rendering ') + '", world, "'"])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('start_delay', default_value='20.0'),
        # mode:=rule (default) or mode:=dl picks config/<mode>.yaml; params:=<file> overrides it
        DeclareLaunchArgument('mode', default_value='rule'),
        DeclareLaunchArgument('params', default_value=PythonExpression(
            ["'", os.path.join(pkg, 'config'), "/' + '", LaunchConfiguration('mode'), "' + '.yaml'"])),
        # control:=python (follower_node drives, default) or cpp (C++ local_path_controller drives
        # on judge's /lf/local_path; config/local_cpp.yaml is applied on top of params)
        DeclareLaunchArgument('control', default_value='python'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}],
             output='screen'),
        TimerAction(period=delay, actions=[
            Node(package='line_follower', executable='follower_node', name='follower_node',
                 parameters=[params, {'use_sim_time': True}], output='screen', condition=python),
            Node(package='line_follower', executable='follower_node', name='follower_node',
                 parameters=[params, local_cpp, {'use_sim_time': True}], output='screen', condition=cpp),
            Node(package='line_follower_control', executable='local_path_controller',
                 name='local_path_controller',
                 parameters=[params, local_cpp, {'use_sim_time': True}], output='screen', condition=cpp)]),
    ])
```

- [ ] **Step 5: `split.launch.py`** — `split_nodes()`를 다음으로 바꾸고, `control` 인자 설명을 `'dummy (current controller), none (run your own control node) or cpp (C++ local_path_controller, config/local_cpp.yaml)'`로 바꾼다. docstring의 `[control:=dummy|none]`도 `[control:=dummy|none|cpp]`로.

```python
def split_nodes(context):
    files = [write_all_nodes(LaunchConfiguration('params_file').perform(context))]
    control = LaunchConfiguration('control').perform(context)
    if control == 'cpp':
        files.append(write_all_nodes(os.path.join(
            get_package_share_directory('line_follower'), 'config', 'local_cpp.yaml')))
    sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    skip = {f'{role}_node' for role in ('planning', 'control')
            if LaunchConfiguration(role).perform(context) in ('none', 'cpp')}
    nodes = [Node(package='line_follower', executable=name, name=name,
                  parameters=[*files, {'use_sim_time': sim_time}], output='screen')
             for name in SPLIT_NODES if name not in skip]
    if control == 'cpp':
        nodes.append(Node(package='line_follower_control', executable='local_path_controller',
                          name='local_path_controller',
                          parameters=[*files, {'use_sim_time': sim_time}], output='screen'))
    return [TimerAction(period=LaunchConfiguration('start_delay'), actions=nodes)]
```
(`planning` 인자에는 'cpp'가 없으므로 `in ('none', 'cpp')`는 control에만 의미가 있다.)

- [ ] **Step 6: `robot.launch.py`** — `_nodes()` 안에서
1. `extras = [...]` 계산과 존재 검사 바로 뒤에 추가:

```python
    cpp = lc('control') == 'cpp'
    if cpp:   # C++ local_path_controller drives (config/local_cpp.yaml overlay, after the others)
        extras.append(os.path.join(get_package_share_directory('line_follower'), 'config', 'local_cpp.yaml'))
```
2. split 분기의 `for n in SPLIT_NODES:` 루프 첫 줄에 `if cpp and n == 'control_node': continue`를 넣고, 루프 뒤에 추가:

```python
        if cpp:
            out.append(TimerAction(period=max(after, delay), actions=[
                Node(package='line_follower_control', executable='local_path_controller',
                     name='local_path_controller', output='screen', parameters=[*split_params, common])]))
```
3. 단일 분기의 `out.append(TimerAction(period=delay, ...follower_node...))` 뒤에 추가(R3: 움직이는 노드는 start_after에 시작):

```python
        if cpp:
            out.append(TimerAction(period=after, actions=[
                Node(package='line_follower_control', executable='local_path_controller',
                     name='local_path_controller', output='screen', parameters=[params, *extras, common])]))
```
4. `generate_launch_description()`에 `DeclareLaunchArgument('control', default_value='python', description='python | cpp (C++ local_path_controller, config/local_cpp.yaml)')` 추가.

- [ ] **Step 7: 패키지·제출**

`src/line_follower/package.xml`: `<exec_depend>line_follower_interfaces</exec_depend>` 아래에 `<exec_depend>line_follower_control</exec_depend>`.

`src/line_follower/Dockerfile.submission`의 COPY / RUN 두 줄을 다음으로:

```dockerfile
# line_follower package (world and robot/track models are bundled unchanged) + the interfaces and
# the C++ control package it launches with control:=cpp
COPY src/line_follower_interfaces /ws/src/line_follower_interfaces
COPY src/line_follower_control /ws/src/line_follower_control
COPY src/line_follower /ws/src/line_follower
RUN . /opt/ros/jazzy/setup.sh && cd /ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && rm -rf build log
```

- [ ] **Step 8: bench 연결** — `experiments/user_base/cpp_control.py`, `run_user.py`, `experiments/oracle/run_oracle_local.py`, `bench.sh`

bench는 주행마다 follower 스크립트 하나만 띄운다. `control_external`이면 그 스크립트가 C++ 노드도 띄워야 하고, 이 일을 `run_user.py`(실제 파이프라인)와 `run_oracle_local.py`(완벽 경로)가 같이 하므로 `experiments/user_base/cpp_control.py`로 뺀다.

먼저 실패하는 시험 — `experiments/user_base/test_cpp_control.py`

```python
from importlib import util
from pathlib import Path

spec = util.spec_from_file_location('cpp_control', Path(__file__).with_name('cpp_control.py'))
cpp_control = util.module_from_spec(spec)
spec.loader.exec_module(cpp_control)


def write(tmp_path, name, text):
    path = tmp_path / name
    path.write_text(text)
    return str(path)


def test_control_external_follows_the_files_then_the_overrides(tmp_path, monkeypatch):
    rule = write(tmp_path, 'rule.yaml', 'follower_node:\n  ros__parameters:\n    planner: rule\n')
    cpp = write(tmp_path, 'local_cpp.yaml', 'follower_node:\n  ros__parameters:\n    control_external: true\n')
    monkeypatch.setenv('LF_PARAMS', rule)
    files = cpp_control.param_files(['--params-file', cpp], 'unused.yaml')
    assert files == [rule, cpp]
    assert cpp_control.control_external([rule], []) is False
    assert cpp_control.control_external(files, []) is True
    assert cpp_control.control_external(files, ['-p', 'follower_node:control_external:=false']) is False
    assert cpp_control.control_external([str(tmp_path / 'missing.yaml')], []) is False


def test_cpp_args_take_the_files_and_only_the_controller_overrides(tmp_path):
    extra = ['--params-file', 'b.yaml', '-p', 'follower_node:planner:=judge',
             '-p', 'local_path_controller:yaw_acc_max:=2.0']
    assert cpp_control.cpp_args(['a.yaml', 'b.yaml'], extra) == [
        '--ros-args', '--params-file', 'a.yaml', '--params-file', 'b.yaml', '-p', 'use_sim_time:=true',
        '-p', 'yaw_acc_max:=2.0']


def test_no_process_without_control_external(tmp_path, monkeypatch):
    monkeypatch.setenv('LF_PARAMS', write(tmp_path, 'rule.yaml', 'follower_node:\n  ros__parameters:\n    planner: judge\n'))
    ctrl = cpp_control.CppController([], 'unused.yaml')
    assert ctrl.proc is None
    ctrl.stop()
```

Run: `python3 -m pytest -q experiments/user_base/test_cpp_control.py`
Expected: FAIL — `cpp_control.py` 없음.

`experiments/user_base/cpp_control.py`

```python
"""DEV ONLY (bench): run the C++ local_path_controller next to a follower in control_external mode.

Used by run_user.py and experiments/oracle/run_oracle_local.py. The C++ node gets the same params
files as follower_node (LF_PARAMS, then every --params-file of the bench profile), use_sim_time and
the profile's '-p local_path_controller:<name>:=<value>' overrides. It starts only when
control_external is true as follower_node will see it (params files in order, then -p overrides).
"""
import atexit
import os
import subprocess

import yaml


def param_files(extra, default):
    """LF_PARAMS (or `default`), then every --params-file of the profile args, in order."""
    return [os.environ.get('LF_PARAMS', default)] + \
        [extra[i + 1] for i, a in enumerate(extra[:-1]) if a == '--params-file']


def control_external(files, extra):
    """control_external as follower_node will see it: params files in order, then -p overrides."""
    value = False
    for path in files:
        try:
            with open(path) as f:
                data = yaml.safe_load(f) or {}
        except OSError:
            continue
        for key in ('/**', 'follower_node', '/follower_node'):
            section = (data.get(key) or {}).get('ros__parameters', {}) or {}
            if 'control_external' in section:
                value = bool(section['control_external'])
    for i, a in enumerate(extra[:-1]):
        if a in ('-p', '--param') and extra[i + 1].startswith('follower_node:control_external:='):
            value = extra[i + 1].rsplit(':=', 1)[1].lower() == 'true'
    return value


def cpp_args(files, extra):
    """The C++ node gets the same params files; '-p local_path_controller:name:=v' goes to it."""
    out = ['--ros-args']
    for path in files:
        out += ['--params-file', path]
    out += ['-p', 'use_sim_time:=true']
    for i, a in enumerate(extra[:-1]):
        if a in ('-p', '--param') and extra[i + 1].startswith('local_path_controller:'):
            out += ['-p', extra[i + 1].split(':', 1)[1]]
    return out


class CppController:
    """The C++ node process (proc None when control_external is off). stop() may be called twice."""

    def __init__(self, extra, default_params):
        files = param_files(extra, default_params)
        self.proc = None
        if control_external(files, extra):
            self.proc = subprocess.Popen(
                ['ros2', 'run', 'line_follower_control', 'local_path_controller', *cpp_args(files, extra)])
        atexit.register(self.stop)

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
```

Run: `python3 -m pytest -q experiments/user_base/test_cpp_control.py`
Expected: PASS (3개).

`experiments/user_base/run_user.py`: `extra = node_scoped(sys.argv[1:])` 줄 바로 아래에 다음 두 줄을 넣고, `_watch()` 안의 `os._exit(0)` 직전에 `_cpp.stop()`을 넣는다(bench가 먼저 죽어도 C++ 노드가 남아 다음 주행의 로봇을 몰지 않게):

```python
from cpp_control import CppController  # noqa: E402
_cpp = CppController(extra, os.path.join(PKG, 'config', 'follower.yaml'))   # control_external: C++ node
```

`experiments/oracle/run_oracle_local.py` — 완벽 경로로 C++ 노드를 튜닝하는 개발 도구(제출물에 들어가지 않는다: 정답을 읽는다). `run_oracle.OracleNode`가 `node.replan`을 덮어쓰므로 보통 oracle에서는 judge replan(`/lf/local_path`를 내는 곳)이 돌지 않는다. 그래서 `replan()`이 `OracleNode.replan(self)` 다음 `self.planner.publish_local_path()`를 부른다(planner는 `judge`여야 한다. `JudgePlanner.publish_local_path`가 `node.path`로 local path를 만들어 낸다, `planning/judge.py:150`). oracle은 완벽한 인지를 뜻하므로 oracle 경로의 점은 모두 본 점(`OBSERVED`, 신뢰도 1.0)으로 내야 한다. judge는 점마다 `self._near_line(node.path, 0.015)`(카메라 지도 선이 1.5 cm 안에 있는지, 점 수만큼의 bool 목록, `planning/judge.py:195`)로 본 점(1.0)과 기억 점(0.6)을 가르므로, 카메라 시야 너머의 oracle 점이 기억 점이 되어 C++의 `v_memory` 상한이 걸린다. 그래서 `OracleLocalNode.__init__`이 이 planner 인스턴스의 `_near_line`만 모든 점에 `True`를 돌려주는 함수로 바꾼다(`judge.py`는 그대로). oracle의 끝 상태는 't'·'len'뿐이라(`run_oracle.py:115`) 'open' 끝 예측 점(0.4→0.1)은 생기지 않는다. `control_external`이면 Task 6 `FollowerNode.replan`처럼 `/lf/path`(끝 상태 + 결승 T)도 낸다: 이것이 없으면 C++ 노드는 끝 상태 'len'·'t'와 결승을 모른다. C++ 노드는 `run_user.py`처럼 `CppController`로 띄우고, `run_oracle.exit_with_parent`를 C++ 노드를 먼저 끄는 판으로 바꾼 뒤 `run_oracle.main(OracleLocalNode)`를 부른다.

```python
#!/usr/bin/env python3
"""DEV ONLY: run_oracle.py's ground-truth route, published as judge's /lf/local_path.

Never part of the submission (it reads Gazebo ground truth through gz-transport). run_oracle's
OracleNode overrides node.replan, so judge's own replan (which publishes /lf/local_path) does not
run under the plain oracle. Here replan() sets the oracle route, then judge builds the local path
from node.path and publishes it (JudgePlanner.publish_local_path, planning/judge.py), every
point observed (confidence 1.0: the oracle stands for perfect perception); in
control_external mode /lf/path (end state + finish T) follows as in FollowerNode.replan. With the
C++ mode overlay the C++ local_path_controller (started here as in run_user.py) drives on a
perfect path: control tuning, docs/superpowers/specs/2026-12-02-local-path-control-design.md 12.

  ORACLE_LEVEL=1 FOLLOWER=experiments/oracle/run_oracle_local.py JOBS=7
  PROFILES='oracle_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml'
  experiments/control/bench.sh out/lpc_or12 10 $(cat experiments/control/decoy12.txt)
  (one shell command, in the lab container at /ws; planner must be judge: local_cpp.yaml sets
  it, a Python profile adds -p planner:=judge)
"""
import os
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_oracle  # noqa: E402  (also puts line_follower, ros_args and user_base on sys.path)
from cpp_control import CppController  # noqa: E402
from ros_args import node_scoped  # noqa: E402


class OracleLocalNode(run_oracle.OracleNode):
    def __init__(self):
        super().__init__()
        if not hasattr(self.planner, 'publish_local_path'):
            raise SystemExit('run_oracle_local.py needs planner: judge (it publishes /lf/local_path)')
        # Perfect perception: every oracle point is observed. JudgePlanner._near_line(pts, radius)
        # returns one bool per point (a camera map line within radius); off the camera map judge
        # would mark the oracle points as memory (0.6) and cap the C++ speed at v_memory. This
        # instance only; planning/judge.py stays untouched.
        self.planner._near_line = lambda pts, radius: [True] * len(pts)
        self.local_logged = False

    def replan(self):
        run_oracle.OracleNode.replan(self)
        self.planner.publish_local_path()
        if self.ext is not None:
            self.ext.publish_path()
        if not self.local_logged and self.planner.last_local is not None:
            self.local_logged = True
            pts = self.planner.last_local['points']
            seen = sum(1 for p in pts if p[3] >= 1.0)
            self.get_logger().info(
                f"ORACLE /lf/local_path published ({len(pts)} points, {seen} observed)")


def exit_with_parent(cpp):
    """run_oracle.exit_with_parent, but stop the C++ node first: left running it would keep
    publishing /cmd_vel and drive the next run's robot on this ROS domain."""
    parent = os.getppid()

    def watch():
        while os.getppid() == parent:
            time.sleep(0.5)
        cpp.stop()
        os._exit(0)
    threading.Thread(target=watch, daemon=True).start()


def main():
    cpp = CppController(node_scoped(sys.argv[1:]), str(run_oracle.PKG / 'config' / 'follower.yaml'))
    run_oracle.exit_with_parent = lambda: exit_with_parent(cpp)
    run_oracle.main(OracleLocalNode)


if __name__ == '__main__':
    main()
```

Run: `python3 -m py_compile experiments/oracle/run_oracle_local.py experiments/user_base/cpp_control.py experiments/user_base/run_user.py`
Expected: 출력 없음(문법 오류 없음). 실제 동작은 Step 11에서 본다.

`experiments/control/bench.sh`

```bash
#!/bin/bash
# Paired bench: judge + Python rule control (judge_py) vs judge + C++ local_path_controller (judge_cpp).
# usage (inside the lab container, /ws): experiments/control/bench.sh <out_dir> <repeat> <map...>
# env: JOBS (default 4, at most 7 per container), LF_PARAMS (default rule.yaml), PROFILES
#      (newline-separated 'name=args' entries replacing the default pair, e.g. a stall-injection
#      profile), FOLLOWER (default experiments/user_base/run_user.py; the perfect path:
#      experiments/oracle/run_oracle_local.py with ORACLE_LEVEL=1).
set -euo pipefail
OUT=$1; REP=$2; shift 2
if [ "${JOBS:-4}" -gt 7 ]; then echo "bench.sh: JOBS must be <= 7 per container" >&2; exit 2; fi
MAPS=()
for _ in $(seq "$REP"); do MAPS+=("$@"); done
: "${PROFILES:=judge_py=-p planner:=judge
judge_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml}"
ARGS=()
while IFS= read -r line; do [ -n "$line" ] && ARGS+=(--profile "$line"); done <<< "$PROFILES"
export LF_PARAMS=${LF_PARAMS:-/ws/src/line_follower/config/rule.yaml}
exec python3 experiments/bench.py "${MAPS[@]}" --follower "${FOLLOWER:-experiments/user_base/run_user.py}" "${ARGS[@]}" \
  --jobs "${JOBS:-4}" --off 0.12 --stall 20 --limit 400 --startup 60 --output "$OUT"
```
`chmod +x experiments/control/bench.sh experiments/control/compare.py experiments/control/render_compare.py experiments/oracle/run_oracle_local.py`.

기본 `PROFILES`의 `judge_py`는 `rule.yaml` 그대로(`speed_profile` 거리 표 포함)라 공식 트랙 최종 확인(Task 9)용이다. 튜닝 맵에서는 Task 8처럼 `PROFILES`에 `-p speed_profile:=[0.0]`(표 없음)을 붙인 Python 기준을 준다.

- [ ] **Step 9: 튜닝 맵 준비 (커밋하지 않음)**

```bash
[ -d experiments/worlds/suites/official_like50/maps ] || \
  cp -r "/home/sion/Line_Tracer /line_follower_ws/experiments/worlds/suites/official_like50/maps" experiments/worlds/suites/official_like50/
python3 experiments/worlds/make_irregular.py
python3 experiments/worlds/make_corner_repeat.py
[ -f experiments/worlds/suites/decoy1000/part0/maps/decoy_0149.sdf ] || \
  python3 experiments/worlds/gen_tiles.py --n 250 --start 0 --seed 1000 --decoys 3 --prefix decoy \
    --out experiments/worlds/suites/decoy1000/part0
ls experiments/worlds/suites/official_like50/maps | head -3; ls experiments/worlds/suites/irregular/maps experiments/worlds/suites/corner_repeat/maps | head
ls experiments/worlds/suites/decoy1000/part0/maps/decoy_0003.*
```
Expected: official_like50 `.sdf`/`.json` 쌍, irregular·corner_repeat `.json`(bench.py가 `.json` 사이드카로 세계를 만든다 — `bench.py:51`), `decoy_0003.json`, `decoy_0003.sdf`, `decoy_0003.stl`(decoy1000 part0 = `make_decoy1000.sh 0`과 같은 seed라 같은 파일, Task 8의 튜닝 맵 12개가 여기 있다). official_like50 맵은 worktree 밖 메인 작업 공간(`/home/sion/Line_Tracer /line_follower_ws`)에 있고 `.gitignore`라, `maps` 폴더가 이미 있으면 복사를 건너뛴다. 생성 파일은 `git status`에 미추적(decoy1000은 `.gitignore`)으로 남겨 두고 커밋하지 않는다.

- [ ] **Step 10: 빌드 + 스모크 주행 (튜닝 맵 2개 × 1회)**

```bash
lab "$CB" 2>&1 | tail -3
docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && JOBS=2 experiments/control/bench.sh out/lpc_smoke 1 \$(head -2 experiments/worlds/suites/official_like50/list.txt)" 2>&1 | tail -5
python3 experiments/control/compare.py out/lpc_smoke
grep -rh "local_path_controller up\|state WAIT -> TRACK\|tick period" out/lpc_smoke | head -5
```
Expected: `results.csv`에 4줄, `judge_cpp` 행의 `progress_m` > 1.0, 로그에 `local_path_controller up`, `state WAIT -> TRACK`, `tick period` 줄이 있다. `judge_cpp`가 출발하지 않으면(`progress_m` ≈ 0) `/lf/local_path`가 오는지(`ros2 topic hz`)와 `control_external`이 실제로 켜졌는지(follower 시작 로그) 먼저 본다.

- [ ] **Step 11: 완벽 경로 oracle 스모크 (`/lf/local_path`가 oracle에서 나오는지)**

```bash
docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && ORACLE_LEVEL=1 FOLLOWER=experiments/oracle/run_oracle_local.py JOBS=1 PROFILES='oracle_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml' experiments/control/bench.sh out/lpc_oracle_smoke 1 experiments/worlds/suites/decoy1000/part0/maps/decoy_0003.sdf" 2>&1 | tail -3
grep -rh "ORACLE route level 1\|ORACLE /lf/local_path published\|local_path_controller up\|state WAIT -> TRACK" out/lpc_oracle_smoke | head -6
python3 -c "import csv; r = next(csv.DictReader(open('out/lpc_oracle_smoke/results.csv'))); print(r['profile'], r['complete'], r['progress_m'])"
```
Expected: 로그에 `ORACLE route level 1 (dev only, uses ground truth)`, `ORACLE /lf/local_path published (N points, M observed)`(N ≥ 2, M = N: 기억 점 0개, oracle은 완벽한 인지), `local_path_controller up (...)`, `state WAIT -> TRACK`이 있고, `results.csv` 한 줄 `oracle_cpp ... progress_m` > 1.0. `ORACLE /lf/local_path published`가 없으면 planner가 judge인지(`local_cpp.yaml`의 `planner: judge`)부터 본다. `planner`가 judge가 아니면 `run_oracle_local.py`가 `needs planner: judge`로 끝난다. M < N이면 `_near_line` 바꿔치기가 안 된 것이다(`OracleLocalNode.__init__`).

- [ ] **Step 12: 분리 모드 왕복 확인**

```bash
docker exec -e ROS_DOMAIN_ID=79 lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && timeout 75 ros2 launch line_follower split.launch.py gui:=false control:=cpp start_delay:=5.0 > /tmp/split_cpp.log 2>&1; grep -c 'state .* -> TRACK' /tmp/split_cpp.log; grep -m1 'local_path_controller up' /tmp/split_cpp.log"
```
Expected: `TRACK` 전환이 1회 이상, `local_path_controller up` 한 줄. (공식 트랙 월드가 열리지만 주행 비교가 아니라 연결 확인용 75초다.)

- [ ] **Step 13: 제출 Docker 빌드 확인**

Run: `docker build -f src/line_follower/Dockerfile.submission -t lf_submission_cpp_test . 2>&1 | tail -3`
Expected: 빌드 성공(`Successfully tagged` 또는 `naming to ...`). 확인 후 `docker rmi lf_submission_cpp_test`.

- [ ] **Step 14: Commit**

```bash
git add src/line_follower/config/local_cpp.yaml src/line_follower/launch/line_follower.launch.py \
        src/line_follower/launch/split.launch.py src/line_follower/launch/robot.launch.py \
        src/line_follower/package.xml src/line_follower/Dockerfile.submission experiments/user_base/run_user.py \
        experiments/user_base/cpp_control.py experiments/user_base/test_cpp_control.py \
        experiments/oracle/run_oracle_local.py \
        experiments/control/bench.sh experiments/control/compare.py experiments/control/test_compare.py \
        experiments/control/render_compare.py
git commit -m "launch/bench: control:=cpp runs the C++ local_path_controller (single, split, robot, submission)" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 8: 튜닝 (완벽 경로 → judge 경로) · 멈춤 주입 · 파라미터 조정

튜닝 규칙(spec 12장):
- **맵:** decoy1000 학습 맵 12개 `decoy_0003 0039 0042 0052 0067 0069 0091 0120 0128 0137 0145 0149`(`gen_tiles --n 250 --start 0 --seed 1000 --decoys 3 --prefix decoy`로 `experiments/worlds/suites/decoy1000/part0/`에 생성). 목록 파일 `experiments/control/decoy12.txt`(Step 1).
- **기준:** Python rule 제어, `speed_profile: []`. `rule.yaml`의 `speed_profile`은 공식 트랙 거리 표라 튜닝 맵에서는 모양과 무관하게 7.2–10.1 m에서 0.7 m/s를 준다(spec 1.2). ROS 인자로는 빈 배열 타입을 정할 수 없으므로 노드 기본값과 같은 `-p speed_profile:=[0.0]`(3개 묶음 0개 = 표 없음)을 준다. **비교:** C++ 제어(`--params-file /ws/src/line_follower/config/local_cpp.yaml`).
- **1단계 완벽 경로:** `FOLLOWER=experiments/oracle/run_oracle_local.py`, `ORACLE_LEVEL=1`(정답 중심선, 시야 거리 0.85 m만). 두 프로파일 모두 `planner: judge`(oracle이 `node.path`를 바꾸므로 경로는 같고, `run_oracle_local.py`가 judge의 `publish_local_path`를 쓴다). 여기서 C++ 파라미터를 정한다.
- **2단계 judge 경로(실제 파이프라인):** 같은 맵·같은 짝을 기본 `FOLLOWER`(`run_user.py`)로.
- 맵마다 짝지어 각 10회(12맵 × 10 = 120쌍). 보고: 완주 McNemar p와 진행 거리 Wilcoxon p(`compare.py` 첫 줄의 `McNemar p`, `progress Wilcoxon p`).
- bench `JOBS` ≤ 7(컨테이너당, `bench.sh`가 검사).
- 참고 측정(spec 1.2, 같은 12맵, Python rule, 각 1회): judge 경로 1/12, 완벽 경로 5/12.

**Files:**
- Create: `experiments/control/decoy12.txt`, `experiments/control/README.md`
- Modify (조정 결과에 따라): `src/line_follower/config/local_cpp.yaml`

**Interfaces:**
- Consumes: Task 7 도구 — `experiments/control/bench.sh <out> <repeat> <map...>`(env `JOBS` ≤ 7, `PROFILES`, `FOLLOWER`, `LF_PARAMS` 기본 `rule.yaml`), `compare.py <out> --a <profile> --b <profile>`(McNemar, Fisher, 진행 Wilcoxon), `experiments/oracle/run_oracle_local.py`(oracle 점은 모두 본 점, 로그 `ORACLE /lf/local_path published (N points, M observed)`), `render_compare.py`. Task 5 노드 파라미터 이름(`-p local_path_controller:<name>:=<value>`, 예: `a_dec`, `yaw_acc_max`). 결과 폴더는 `out/`(커밋 안 함).

- [ ] **Step 1: 튜닝 맵 목록**

```bash
[ -f experiments/worlds/suites/decoy1000/part0/maps/decoy_0149.sdf ] || \
  python3 experiments/worlds/gen_tiles.py --n 250 --start 0 --seed 1000 --decoys 3 --prefix decoy \
    --out experiments/worlds/suites/decoy1000/part0
for n in 0003 0039 0042 0052 0067 0069 0091 0120 0128 0137 0145 0149; do
  echo experiments/worlds/suites/decoy1000/part0/maps/decoy_$n.sdf
done > experiments/control/decoy12.txt
xargs ls < experiments/control/decoy12.txt | wc -l
```
Expected: `12`. 맵 파일은 커밋하지 않고(`.gitignore`) 목록 `decoy12.txt`만 커밋한다.

- [ ] **Step 2: 1단계 — 완벽 경로 짝 비교 (12맵 × 10회 = 120쌍)**

```bash
docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && ORACLE_LEVEL=1 FOLLOWER=experiments/oracle/run_oracle_local.py JOBS=7 PROFILES='oracle_py=-p planner:=judge -p speed_profile:=[0.0]
oracle_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml' experiments/control/bench.sh out/lpc_or12 10 \$(cat experiments/control/decoy12.txt)" > /tmp/claude-1000/lpc_or12.log 2>&1
python3 experiments/control/compare.py out/lpc_or12 --a oracle_py --b oracle_cpp
for d in out/lpc_or12/*_*/; do grep -rqs "ORACLE /lf/local_path published" "$d" || echo "no local path: $d"; done | head -3
```
Expected: `120 pairs: oracle_py a/120, oracle_cpp b/120; only oracle_py x, only oracle_cpp y; McNemar p = ..., Fisher p = ..., progress Wilcoxon p = ...`와 진행·속도·랩·옆 오차 줄. 마지막 명령은 출력이 없다(모든 주행에서 oracle 경로가 `/lf/local_path`로 나갔다). 숫자를 그대로 기록한다.

- [ ] **Step 3: 조정 (완벽 경로에서, 한 번에 한 파라미터)**

2단계 전에 C++ 파라미터를 완벽 경로에서 정한다. Step 2에서 C++이 기준보다 나쁘거나 이탈하는 맵은 `render_compare.py`로 본다(아래 마지막 명령, `<NN>`은 볼 맵 번호 = `results.csv` `name`의 앞 두 자리, `_01`이 첫 프로파일 `oracle_py`, `_02`가 `oracle_cpp`). 조정 후보는 아래 순서로 한 번에 한 파라미터, 한 값씩 본다. 값마다 현재 설정 `oracle_cpp`와 `-p local_path_controller:<이름>:=<값>`을 붙인 후보 프로파일을 같은 12맵 × 10회로 짝 비교한다(아래 첫 명령이 `a_dec` 예; 다른 후보는 후보 프로파일 이름, `-p` 값, 출력 폴더만 표대로 바꾼다).

| 순서 | 이름 | 기본 | 시도 값 | 후보 프로파일 / 출력 폴더 |
|---|---|---|---|---|
| 1 | `a_dec` | 0.3 | 0.45 | `oracle_cpp_a_dec` / `out/lpc_or12_a_dec` |
| 2 | `v_straight` | 0.6 | 0.45 | `oracle_cpp_v_straight` / `out/lpc_or12_v_straight` |
| 3 | `corner_approach_v` | 0.06 | 0.042 (×0.7), 0.078 (×1.3) | `oracle_cpp_corner_approach_v_lo` / `out/lpc_or12_corner_approach_v_lo`, `..._hi` |
| 4 | `corner_slow_dist` | 0.12 | 0.084 (×0.7), 0.156 (×1.3) | `oracle_cpp_corner_slow_dist_lo` / `out/lpc_or12_corner_slow_dist_lo`, `..._hi` |
| 5 | `t_stale` | 0.15 | 0.105 (×0.7), 0.195 (×1.3) | `oracle_cpp_t_stale_lo` / `out/lpc_or12_t_stale_lo`, `..._hi` |

채택 규칙은 모든 후보에 같다: 완주율이 떨어지지 않고(McNemar로 유의하게 나쁘지 않음) 진행 거리가 나빠지지 않으며(Wilcoxon) 속도가 오를 때만 한다. 한 파라미터의 두 값(lo, hi)이 다 넘으면 평균 속도가 높은 쪽을 쓴다. 채택한 값은 `local_cpp.yaml`에 반영하고, 다음 후보는 그 설정을 `oracle_cpp`로 삼아 비교한다.

```bash
docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && ORACLE_LEVEL=1 FOLLOWER=experiments/oracle/run_oracle_local.py JOBS=7 PROFILES='oracle_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml
oracle_cpp_a_dec=--params-file /ws/src/line_follower/config/local_cpp.yaml -p local_path_controller:a_dec:=0.45' experiments/control/bench.sh out/lpc_or12_a_dec 10 \$(cat experiments/control/decoy12.txt)" > /tmp/claude-1000/lpc_or12_a_dec.log 2>&1
python3 experiments/control/compare.py out/lpc_or12_a_dec --a oracle_cpp --b oracle_cpp_a_dec
python3 experiments/control/render_compare.py out/lpc_or12/<NN>_01 out/lpc_or12/<NN>_02 \
  --left-label "기존: Python rule (완벽 경로)" --right-label "새: C++ local path (완벽 경로)" --out out/lpc_or12_<NN>.mp4
```

- [ ] **Step 4: 2단계 — judge 경로 짝 비교 (같은 12맵 × 10회, Step 3에서 정한 설정)**

```bash
docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && JOBS=7 PROFILES='judge_py=-p planner:=judge -p speed_profile:=[0.0]
judge_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml' experiments/control/bench.sh out/lpc_jd12 10 \$(cat experiments/control/decoy12.txt)" > /tmp/claude-1000/lpc_jd12.log 2>&1
python3 experiments/control/compare.py out/lpc_jd12
```
Expected: `120 pairs: judge_py a/120, judge_cpp b/120; ...; McNemar p = ..., Fisher p = ..., progress Wilcoxon p = ...`와 진행·속도·랩·옆 오차 줄. 성공 기준 1(완주율이 기준보다 유의하게 나쁘지 않고(McNemar) 평균 속도가 빠름, 진행 Wilcoxon p를 함께 적음)을 1단계와 2단계 각각 판정한다. 나쁜 맵은 Step 3의 `render_compare.py`를 `out/lpc_jd12`로 돌려 본다.

- [ ] **Step 5: 참고 — 연속 급회전 맵 (irregular 10 + corner_repeat 2, × 2회, judge 경로)**

```bash
docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && JOBS=7 PROFILES='judge_py=-p planner:=judge -p speed_profile:=[0.0]
judge_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml' experiments/control/bench.sh out/lpc_irr 2 experiments/worlds/suites/irregular/maps/irregular_0{0..9}.json experiments/worlds/suites/corner_repeat/maps/corner4_flat.json experiments/worlds/suites/corner_repeat/maps/corner4_hill.json" > /tmp/claude-1000/lpc_irr.log 2>&1
python3 experiments/control/compare.py out/lpc_irr
```
Expected: 24쌍 결과. 조정 채택 근거로는 쓰지 않는다(참고: 판단 팀 기록 judge + Python 4/24, 그때는 `rule.yaml` 그대로 `speed_profile` 켬).

- [ ] **Step 6: 멈춤 주입 (official_like50 5맵 × 2회, 3 s마다 0.3 s 입력 끊김)**

```bash
docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && JOBS=4 PROFILES='judge_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml
judge_cpp_drop=--params-file /ws/src/line_follower/config/local_cpp.yaml -p local_path_controller:test_drop_period_s:=3.0 -p local_path_controller:test_drop_len_s:=0.3' experiments/control/bench.sh out/lpc_drop 2 \$(head -5 experiments/worlds/suites/official_like50/list.txt)" > /tmp/claude-1000/lpc_drop.log 2>&1
python3 experiments/control/compare.py out/lpc_drop --a judge_cpp --b judge_cpp_drop
grep -rh "STALL INJECTION ON" out/lpc_drop | head -1; grep -rhc -e "-> HOLD" out/lpc_drop | paste -sd+ | bc
```
Expected: 주입 로그 확인, HOLD 전환 다수, 성공 기준 2(주입 완주율 ≥ 주입 없음의 90 %) 판정.

- [ ] **Step 7: 틱 주기**

```bash
grep -rh "tick period" out/lpc_jd12 | awk '{for(i=1;i<=NF;i++){if($i=="p50")a+=$(i+1); if($i=="p95"){b+=$(i+1); n++}}} END{print "C++ p50", a/n, "ms p95", b/n, "ms over", n, "reports"}'
```
Expected: p95 ≤ 12 ms(성공 기준 3). 기준 쪽 Python 제어 틱은 `follower_node`에 주기 로그가 없으므로 "측정 안 함"으로 적는다(필요하면 별도 작업으로 `CallbackTiming`을 단일 노드에 붙인다 — 이번 범위 밖).

- [ ] **Step 8: 결과 기록** — `experiments/control/README.md`

다음 형식으로, 실제로 돌린 명령과 숫자만 적는다(돌리지 않은 것은 "안 돌림"):

```markdown
# 제어: C++ local path controller 실험 기록

설계: docs/superpowers/specs/2026-12-02-local-path-control-design.md · 계획: docs/superpowers/plans/2026-12-02-local-path-control.md

## <날짜> 짝 비교 (튜닝 맵 decoy1000 학습 12맵, Gazebo bench, rule.yaml + `speed_profile: []`)
| 단계 | 경로 · 맵 | 쌍 | Python 완주 | C++ 완주 | McNemar p | Fisher p | 진행 Wilcoxon p | 평균 속도 py / cpp | 랩(둘 다 완주) py / cpp | 옆 오차 py / cpp |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 완벽 경로 oracle (ORACLE_LEVEL=1), 12맵 × 10 | | | | | | | | | |
| 2 | judge 경로, 12맵 × 10 | | | | | | | | | |
| 참고 | judge 경로, irregular 10 + corner_repeat 2, × 2 | | | | | | | | | |

## 멈춤 주입 (3 s마다 0.3 s)
## 틱 주기
## 조정 내역 (완벽 경로: 값, 짝 비교 결과, 채택 여부)
## 명령
```

- [ ] **Step 9: Commit**

```bash
git add experiments/control/decoy12.txt experiments/control/README.md src/line_follower/config/local_cpp.yaml
git commit -m "control: tuning on the perfect path then the judge path, stall injection and tick timing of the C++ controller" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 9: 최종 확인 · CI · 문서 · PR 준비

**Files:**
- Modify: `experiments/control/README.md`, `docs/NODE_DEV_GUIDE.md`(제어 노드 바꿔 끼우기 절에 `control:=cpp` 한 단락)

- [ ] **Step 1: 공식 트랙 최종 확인 (설정 확정 후 1회만, R8)**

공식 트랙 ×10, judge 판단, Python rule(`rule.yaml` 그대로: 공식 트랙용 `speed_profile` 거리 표 포함, `bench.sh` 기본 `judge_py`) 대 C++ 모드(`judge_cpp`, Task 8에서 정한 `local_cpp.yaml`), 그리고 `experiments/control/render_compare.py` 좌우 영상(왼쪽 Python, 오른쪽 C++). 공식 트랙, 평가 seed 0–39, decoy 시험 맵 950–999는 최종 확인에만 쓰는 세트다(R8): 이 결과를 보고 파라미터를 다시 바꾸지 않는다.

```bash
docker exec -e LAB_NAME=lf_c lf_c bash -c "source /opt/ros/jazzy/setup.bash; source /ws/install_lab/setup.bash; cd /ws && JOBS=5 experiments/control/bench.sh out/lpc_official 10 /ws/src/line_follower_bringup/worlds/line_track.sdf" > /tmp/claude-1000/lpc_official.log 2>&1
python3 experiments/control/compare.py out/lpc_official
python3 experiments/control/render_compare.py out/lpc_official/01_01 out/lpc_official/01_02 \
  --left-label "기존: judge + Python rule" --right-label "새: judge + C++ local path" --out out/lpc_official_01.mp4
```
Expected: `10 pairs: judge_py a/10, judge_cpp b/10; ...; McNemar p = ..., Fisher p = ..., progress Wilcoxon p = ...`. 성공 기준 4(공식 ≥ 9/10, 랩 < 기준). 결과와 영상 경로(`out/lpc_official_01.mp4`, 왼쪽 Python, 오른쪽 C++)를 README에 적는다.

- [ ] **Step 2: CI 5단계 로컬 실행 (R9)**

```bash
sha256sum -c SHA256SUMS | tail -1
python3 -m pytest -q src/line_follower_tests/test/test_static_policy.py src/line_follower_tests/test/test_asset_integrity.py
python3 .github/scripts/check_deps.py
lab "$CB && export ROS_DOMAIN_ID=78 && $CT --ctest-args -E 'test_pipeline_launch|test_gcs_launch|test_component_launch' && $CR" 2>&1 | tail -5
docker build -t lf_competition_test . 2>&1 | tail -2 && docker rmi lf_competition_test
```
Expected: 모두 통과. colcon test 실패 수가 Task 1 Step 1 기준선보다 많으면 원인을 고친다.

- [ ] **Step 3: 문서** — `docs/NODE_DEV_GUIDE.md` 제어 절에 추가

```markdown
**C++ 제어(`control:=cpp`, 2026-12):** `ros2 launch line_follower line_follower.launch.py control:=cpp`(분리 모드는 `split.launch.py control:=cpp`). judge의 `/lf/local_path`를 `line_follower_control/local_path_controller`(C++, 100 Hz)가 받아 `/cmd_vel`을 낸다. `follower_node`는 `control_external: true`로 `/lf/pose`, `/lf/path`만 낸다. 설정은 `config/local_cpp.yaml`(rule.yaml 위에 덮음). 설계 `docs/superpowers/specs/2026-12-02-local-path-control-design.md`, 실험 `experiments/control/README.md`.
```

- [ ] **Step 4: Commit + 사용자 확인**

```bash
git add docs/NODE_DEV_GUIDE.md experiments/control/README.md
git commit -m "docs: control:=cpp usage and final official-track check" -m "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
git log --oneline origin/main..HEAD
```
push와 PR(`control/local-cpp` → `main`)은 사용자에게 결과 요약과 함께 물어본 뒤에만 한다. PR 본문에는 spec 13장(공용 파일·정책 시험 변경, 판단 팀 요청 3가지)과 Task 8–9 숫자를 넣고 마지막 줄에 `🤖 Generated with [Claude Code](https://claude.com/claude-code)`.
