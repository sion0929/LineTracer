# Python 제어의 LocalPath 전환 검토

검토 기준은 `lead-planning`의 `ce430bd`다. 오너에게 제안하는 순서는 `/lf/local_path`를 진단용으로 먼저 수신하고, 프레임·시각·외삽 경계를 확인한 뒤 선택적으로 제어에 적용하는 것이다. 현재 기본값은 `planner=rule`, `controller=rule`이다. 이 조사에서 제어 코드와 설정을 수정하지 않았다.

## 현재 명령이 만들어지는 경로

| 구성 | 현재 입력과 처리 | 확인 위치 |
|---|---|---|
| 분리 노드 | `planning_node.on_patch()`가 지도를 갱신한다. 전체 재동기화 패치와 자세가 없는 경우를 빼고 `replan()` 뒤 `LinePath`를 `/lf/path`에 발행한다. 점은 odom 좌표이고 `end_state`, `has_t_point`, `t_point`를 함께 보낸다. | `split/planning_node.py:56`, `split/codec.py:226`, `LinePath.msg:1` |
| 분리 제어 | `ControlNode.on_path()`가 점과 종료 상태를 교체하고 첫 결승점을 유지한다. `on_pose()`가 `/lf/pose`의 자세와 주행 상태를 갱신한다. 공통 `control()`을 50 Hz로 호출하고, 제어 노드에 만든 planner는 `prune()`에 쓴다. | `split/control_node.py:33`, `:42`, `:50`, `:56` |
| 단일 노드 | `FollowerNode.on_image()`에서 인지 갱신이 성공하면 `replan()`이 같은 객체의 `node.path`를 갱신한다. 50 Hz 제어 타이머가 이 경로를 직접 읽는다. | `follower_node.py:54`, `:67`, `:77` |
| 공통 제어 | 출발 대기와 종료 확인 → 경로 프루닝 → 현재 자세 기준 로봇 좌표 변환 → 경로 부족 시 기존 탐색 → `controller.compute(rp, dt)` → 흔들림 감속과 `/cmd_vel` 발행. Rule의 추종점은 속도에 따른 lookahead로 고른다. 종료 접근은 odom 결승점으로 판단하며, `path_end == 'open'`이면 알려진 경로 길이로 감속한다. | `node_core.py:471`, `:491`, `:499`, `:518`, `planning/rule.py:42`, `control/rule.py:53`, `:64` |

여기서 검토하는 토픽은 Python Judge가 발행하는 `/lf/local_path`다. 인지 지도 디버그용 `/lf/perception/local_path`는 `nav_msgs/Path`이고, 별도 C++ 스택은 `/path/local`의 `LocalPath`를 읽어 안전 노드로 속도 후보를 보낸다. C++ 구독기의 토픽 리맵만으로 Python 제어 경로를 전환할 수 없다. [인지 발행부](../../src/line_follower/line_follower/split/map_node.py#L68) · [C++ 제어 구독부](../../src/line_follower_control/src/motion_controller_node.cpp#L51)

## Judge가 보내는 LocalPath

- `JudgePlanner.replan()`은 일반 판단 경로를 만든 뒤 `publish_local_path()`를 호출한다. 내부 `last_local`의 점은 odom이며, ROS 매핑에서 **발행 당시 판단기의 자세**로 `base_link` 좌표를 만든다. 이때 `header.stamp`에는 판단 노드의 현재 시간이 들어간다. 점이 부족하면 `last_local=None`으로 갱신하고 메시지는 발행하지 않는다. [Judge 발행부](../../src/line_follower/line_follower/planning/judge.py#L185)
- 점마다 `x,y,source,confidence,uncertainty`를 채운다. 기본은 지도 선 1.5 cm 이내면 OBSERVED·1.0, 그 외는 MEMORY_UPDATED·0.6이다. 외삽도 MEMORY_UPDATED이며 신뢰도는 0.4에서 0.1로 낮아진다. 옵션에 따라 지도 신뢰도를 사용하고, 덱 추적점은 셀 certainty로 표시한다. `uncertainty=1-confidence`이며 현재 점별 시각과 `segment_id`는 채우지 않는다. 분류나 신뢰도만으로 외삽 여부를 확정할 수 없다. [점 메시지](../../src/line_follower_interfaces/msg/PathPoint.msg) · [점 생성부](../../src/line_follower/line_follower/planning/local_path.py#L74)
- 목표점은 첫 경로점부터 누적 0.25 m에 도달한 점이다. 그 길이가 없으면 마지막 점을 사용하고 목표 방향은 0으로 설정한다. `mode`는 앞 최대 15점의 60% 이상이 관측점이면 VISION_TRACKING, 그 외는 MEMORY_TRACKING이다. 현재 Python 제어기는 이 값과 목표점을 읽지 않는다. [메시지 매핑](../../src/line_follower/line_follower/planning/judge.py#L267) · [모드 산출](../../src/line_follower/line_follower/planning/local_path.py#L143)
- `speed_limit`은 m/s다. `v_max`, 열린 경로 종단까지의 제동 거리, 경로 곡률로 계산하며 외삽 구간은 제동용 알려진 거리에 포함하지 않는다. 덱 추적은 추가로 최소 셀 certainty 기반 배율을 적용한다. 메시지 기본 `valid_until`은 0이다. 250 ms 유효기간은 덱 추적이 실제 발동하거나 `corner_braking`, `shape_path`, `local_evidence`, `curve_recovery`가 켜졌을 때만 채운다. [속도 계산](../../src/line_follower/line_follower/planning/local_path.py#L98) · [만료 설정](../../src/line_follower/line_follower/planning/judge.py#L253)

## 기본값을 유지하는 전환안

제안 파라미터는 시작 시 읽는 `control_path_source=legacy`다. `shadow`에서는 입력을 캐시하고 현재 경로와 비교하되 기존 제어를 그대로 실행한다. `local_path`는 검증을 통과한 경로만 선택한다. 일반적인 일시 손실에는 시각 검증을 통과한 legacy 데이터로 복귀하고, 양쪽이 만료되면 감속·정지한다. 시작 직후 연결 대기와 주행 중 단절은 별도로 센다. `shadow`와 `local_path` 기본 오버레이에서는 `planner=judge`가 필요하다. 기능 검증 시에는 Judge/legacy와 Judge/local_path를 비교하고 Rule/legacy 기준도 별도로 둔다.

| 변경 위치 | 오너 승인 후 검토할 변경 |
|---|---|
| `node_core.py`의 `declare_follower_parameters()`, `ControlLoop.init_control_state()` 및 `control()` | 입력 선택과 만료 검사, 자세 기준 변환, 소스 변경 시 PID 상태 초기화, 명령에 적용되는 속도 상한을 공통화한다. 후보 경로는 planner의 `node.path`와 별도로 관리한다. 기존 결승 래치와 출발 대기를 유지한다. |
| `split/control_node.py`의 `__init__()`, `on_path()`, `on_pose()`, 새 `on_local_path()` | Judge의 `LocalPath`와 호환되는 reliable QoS로 구독한다. `/lf/path`는 fallback과 결승에 사용한다. `LfPose` 스탬프와 필요 시 자세 이력을 유지하며, DDS 도착 순서로 서로 다른 프레임의 점·종료 상태를 섞지 않는다. |
| `follower_node.py`의 `replan()`와 `planning/judge.py`의 `publish_local_path()`, `_publish_local_message()` | 단일 노드는 같은 프로세스의 odom 후보와 기준 시각을 읽는다. 분리 모드는 planner가 실제로 사용한 odom 기준 자세와 해당 자세의 스탬프를 제공한다. pose 스탬프와 카메라 입력 시각을 구분하려면 `split/planning_node.py:on_pose()/on_patch()`에서 둘 다 전달한다. |
| `LocalPath.msg`, `PathPoint.msg`, `LinePath.msg` 및 `planning/local_path.py:build()` | 진단 단계는 현재 메시지를 재사용한다. 실제 입력 전환에는 odom 기준 자세·시각 또는 사전에 합의한 odom 좌표 계약, 명시적인 외삽 접미부 개수나 추종 가능 점 수, 신뢰할 수 있는 만료 시각이 필요하다. 종료 상태와 결승점은 같은 후보에 묶거나 기존 LinePath와 공통 프레임 ID로 결합한다. 공유 `LocalPath.msg` 수정 시 C++ 소비자와 함께 빌드·검증한다. |
| `control/rule.py:compute()`, `control/base.py`, `control/learned.py` | 제동과 lookahead 계산 단계에 상한을 전달한다. 최종 명령은 컨트롤러·rocking·학습 residual 이후에도 상한 계약을 만족시키고 각속도는 제한된 속도로 다시 계산한다. 첫 적용에서는 Rule 조향을 재사용하고 `target_point`, `mode`, `confidence`는 진단에 쓴다. |
| `config/rule.yaml`, `config/robot.yaml`, `split/params.py:to_all_nodes()`, `launch/split.launch.py:split_nodes_actions()` 및 `launch/robot.launch.py` | 기존 YAML은 우선 그대로 두고 별도 오버레이로 켠다. 적용 대상을 분리 모드에서는 `control_node`, 단일 모드에서는 `follower_node`로 확인한다. 후보 설정에는 `control_local_path_timeout_sec=0.25`와 신선한 legacy fallback을 명시한다. |

## 전환 시 확인할 위험

1. **시각과 좌표.** 현재 기본 메시지의 0 만료는 유효 데이터로 수용하기에 부족하다. 명시적 만료와 수신자 최대 경과시간을 함께 검사하고, 오래된·역순·미래·시계 리셋 데이터는 거부한다. 스탬프가 발행 시각인 만큼 입력이 이미 오래됐는지도 별도로 확인한다. 분리 모드의 map/path_map은 원 패치 스탬프를 전달하지만 `planning_node`가 사용하는 자세는 가장 최근 `/lf/pose`이고, `LinePath`와 `LocalPath`의 헤더 시각도 다르다. 수신 순간 자세를 발행 기준 자세로 간주하면 정지한 지도상의 경로가 로봇과 함께 이동한다.
2. **외삽과 경로 손실.** 기본 open LocalPath는 보통 2 cm 간격으로 약 24 cm를 추가한다. 발행용 목표점도 그 접미부를 고를 수 있다. 첫 적용에서는 외삽을 추종·제동 거리에서 제외하고, 2점 미만·NaN·좌표 변환 실패·만료는 사용할 수 없는 상태로 분류한다. 무효 후보가 발행되지 않는 경우도 있으므로 타이머에서 캐시를 재검사한다. 기존 탐색의 creep을 오래된 입력의 정지 정책에 그대로 적용하면 만료 이후에도 전진할 수 있다.
3. **속도 상한.** `speed_limit`을 목표 속도로 쓰면 기존 `speed_profile`, `v_hill`, 종점 감속, 곡률/가속 제한을 우회할 수 있다. 새 상한은 이 제약들과 함께 적용한다. `RuleController.compute()`의 기존 감속 램프와 공통 rocking 감속 처리로 인해 요청 속도를 즉시 내리지 못할 수 있으므로, 강제 상한과 평상시 감속 목표의 우선순위를 명시한다. `v_min`보다 작은 상한이나 0도 표현 가능해야 한다. `v`만 마지막에 줄이면 계산 당시 `w`와의 비율이 바뀌므로 순수 추종에서 의도했던 곡률과 달라진다.
4. **Rule과 결승.** Rule planner는 Judge의 LocalPath 발행이 없으며 두 planner의 분기·코너·결승 판단도 다르다. 전환 전후에 Rule→Judge와 입력 변경을 같이 적용하면 원인을 가를 수 없다. LocalPath에는 `end_state`와 수락된 T 위치가 없으므로 그대로 바꾸면 열린 경로 감속과 결승 정지의 계약이 사라진다. 전환 시 PID 상태, 같은 틱의 경로·종료 정보, 단일 노드에서 판단 경로가 제어에 의해 변형되는지 확인한다.
5. **실물 지연.** 250 ms에 0.12 m/s로 3.0 cm, 0.25 m/s로 6.25 cm 이동한다. 이 거리에 촬영→발행 지연과 회전 오차가 더해진다. 실제 Jetson에서는 카메라 캡처→판단 발행→제어 수신→`/cmd_vel`의 p50/p95/p99와 deadline 초과율을 기록해야 한다. 전원·조명·부하 조건에서 만료, 정지, 복귀와 50 Hz 명령 주기를 확인한 뒤 전환 여부를 판단한다.

## CPU 재생에서 비교한 횡차이

기존 `crest_tiles/A_tile_017`의 지도 갱신 프레임을 사용했다. `ea4f697`의 인지 패키지를 읽기 전용으로 불러오고 판단은 이 워크트리의 코드를 사용했다. 동일 지도에서 Judge 기본, Judge+덱 옵션, Rule 기본을 실행했다. 비교 기준은 **기본 Judge가 같은 재계획 직후 만든 odom `node.path`**다. 비교 대상은 기본 Judge의 LocalPath, 덱 후보의 LocalPath, 기본 Rule의 odom 경로다.

프레임마다 로봇 기준 앞 5·10·15·20·25·30 cm에서 두 폴리라인이 모두 +x 방향으로 통과하는 위치를 선형 보간했다. 순서대로 첫 통과를 선택했다. 양쪽이 교차하는 위치가 한 곳 이상인 프레임만 분포에 넣고, 프레임별 최대 `|Δy|`의 중앙값·p95·최댓값을 계산했다. 따라서 한쪽에만 있는 외삽 접미부는 횡차이에 포함되지 않으며 따로 집계했다. 하강과 직후 0.5 m는 GT 진행 좌표로 구분했다.

| 비교 대상 | 구간 | 비교 가능 / 전체 프레임 | 대응 위치 수 | 프레임 최대 횡차이 p50 / p95 / max (cm) |
|---|---|---:|---:|---:|
| 기본 Judge LocalPath | 전체 | 1,488 / 1,532 | 7,810 | 0 / 0 / 0 |
| 기본 Judge LocalPath | 하강 | 53 / 53 | 318 | 0 / 0 / 0 |
| 기본 Judge LocalPath | 직후 0.5 m | 59 / 59 | 352 | 0 / 0 / 0 |
| 덱 옵션 Judge LocalPath | 전체 | 1,488 / 1,532 | 7,743 | 0 / 0 / 0.187 |
| 덱 옵션 Judge LocalPath | 하강 | 53 / 53 | 251 | 0 / 0.180 / 0.187 |
| 덱 옵션 Judge LocalPath | 직후 0.5 m | 59 / 59 | 352 | 0 / 0 / 0 |
| Rule odom 경로 | 전체 | 1,482 / 1,532 | 7,801 | 0.103 / 3.360 / 16.403 |
| Rule odom 경로 | 하강 | 53 / 53 | 318 | 0.045 / 0.086 / 0.089 |
| Rule odom 경로 | 직후 0.5 m | 59 / 59 | 352 | 0.044 / 2.051 / 4.096 |

기본 Judge에서 겹치는 곳은 모두 일치했지만, LocalPath만 가진 외삽 접미부가 542프레임에 걸쳐 총 6,504점 있었다. 프레임당 12점·0.24 m다. 덱 옵션은 하강에서 26/53프레임의 횡차이가 0이 아니었다. 하강 공통 샘플도 318점에서 251점으로 줄었다. 그 차이는 두 경로가 모두 닿는 범위에서만 측정했다.

기록된 자세를 고정해 재계획 직후의 기하를 비교했다. 50 Hz 제어 프루닝, DDS 유효기간, 실제 속도 명령, Jetson 지연과 폐루프 주행은 안 돌림. 지도 재구성에도 로그에 없는 add-only·freeze 이벤트 차이가 남아 있다.

## 실행한 명령

두 워크트리의 코드만 읽으며 Python 프로세스 하나로 재생했다. 아래 명령을 `lead-planning` 루트에서 실행한다.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=experiments/planning \
LF_SRC=/home/rvlab/orca/workspaces/26_robotprogramming_project/p14-map-layers/src/line_follower \
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1 \
nice -n 19 /home/rvlab/miniforge3/envs/lf_b_dl/bin/python -c 'import importlib.util
import json
from pathlib import Path
import sys

import numpy as np
import replay_descent_deck as replay
from offline_eval import FakeNode, load_params, set_grid_env

run = Path(sys.argv[1])
log = run / "perception_log"
set_grid_env(json.loads((log / "meta.json").read_text()))
import line_follower
plan = Path("src/line_follower/line_follower/planning")
name = "line_follower.planning"
spec = importlib.util.spec_from_file_location(name, plan / "__init__.py", submodule_search_locations=[str(plan)])
module = importlib.util.module_from_spec(spec)
sys.modules[name] = line_follower.planning = module
spec.loader.exec_module(module)
from line_follower.perception.log import load
from line_follower.perception.stage import PerceptionStage
from line_follower.planning import make_planner
from line_follower.split.codec import SLOPE_NAMES
from line_follower import line_map as lm

meta, data = load(log)
options = load_params("src/line_follower/config/rule.yaml")
nodes = [FakeNode(options) for _ in range(3)]
nodes[0].params["map_obs_layers"] = True
m = PerceptionStage.make_map(nodes[0])
lm.WIDE_TURNS = bool(nodes[0].params["trace_wide"])
for node, label in zip(nodes, ("judge", "judge:descent_deck_path", "rule")):
    node.map = m
    node.planner = make_planner(label, node)
route, origin, trajectory = replay.load_route(run)
gt = replay.Centerline(route["centerline"], origin)
ramp, = route["ramps"]
s0 = ramp["s0"] + ramp["up"] + ramp["deck"]
s1 = s0 + ramp["down"]
stations = np.arange(0.05, 0.301, 0.05)

def profile(path, node):
    values = np.full(len(stations), np.nan)
    if len(path) < 2:
        return values
    xy = np.array([node.to_robot(x, y) for x, y in path])
    for (ax, ay), (bx, by) in zip(xy[:-1], xy[1:]):
        take = np.isnan(values) & (ax <= stations) & (stations <= bx)
        if bx > ax and np.any(take):
            values[take] = ay + (stations[take] - ax) * (by - ay) / (bx - ax)
    return values

phases = ("all", "descent", "post")
families = ("judge", "deck", "rule")
stats = {f:{p:[] for p in phases} for f in families}
counts = {p:0 for p in phases}
native_suffix, native_n = [], []
for i in np.flatnonzero(data["used"]):
    pose = tuple(float(v) for v in data["pose"][i])
    slope = SLOPE_NAMES.get(int(data["slope"][i]), "flat")
    line, valid, far = (data[k][i].astype(np.uint8) * 255 for k in ("line", "valid", "far"))
    m.update(line, valid, pose, far_mask=far, slope=slope, elev=float(data["elev"][i]))
    for node in nodes:
        node.pose, node.travel, node.slope_state = pose, float(data["travel"][i]), slope
        node.planner.replan()
    judge, deck, rule = nodes
    jp = judge.planner.last_local
    dp = deck.planner.last_local
    current = profile(judge.path, judge)
    other = (
        profile([(x, y) for x, y, *_ in jp["points"]], judge) if jp else profile([], judge),
        profile([(x, y) for x, y, *_ in dp["points"]], deck) if dp else profile([], deck),
        profile(rule.path, rule),
    )
    if jp is not None and jp["predicted"]:
        n = jp["predicted"]
        points = jp["points"]
        xy = np.array([p[:2] for p in points[-n-1:]])
        native_suffix.append(float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()))
        native_n.append(n)
    s = replay.frame_progress(float(data["t"][i]), pose, gt, trajectory)
    selected = ["all"]
    if s0 <= s < s1:
        selected.append("descent")
    elif s1 <= s <= s1 + 0.5:
        selected.append("post")
    for phase in selected:
        counts[phase] += 1
        for family, line in zip(families, other):
            delta = np.abs(line - current) * 100
            samples = int(np.count_nonzero(np.isfinite(delta)))
            if samples:
                stats[family][phase].append((float(np.nanmax(delta)), samples))

print("total", counts)
for family, subset in stats.items():
    for phase, rows in subset.items():
        if rows:
            gap, n = np.array(rows).T
            print(family, phase, "frames", len(gap), "samples", int(n.sum()), "nonzero", int((gap > 1e-6).sum()),
                  "cm mean/p50/p95/max", np.mean(gap), *np.percentile(gap,[50,95,100]))
print("predicted", len(native_n), sum(native_n), "extension m p50/p95/max", *np.percentile(native_suffix,[50,95,100]))' \
  /home/rvlab/26_robotprogramming_project/experiments/results/lead/crest_tiles/A_tile_017
```
