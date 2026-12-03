# 2026-12-02 통합 검증

`integ/20261202`는 `dev/two-track`의 `0c1089f`에서 분기했다. 통합 순서는 다음과 같다.

| 순서 | 원본 끝 커밋 | 반영 커밋 |
|---:|---|---|
| 1 | `b29337c` 미러 생성기 수정 | `3b9cce8` 체리픽 |
| 2 | `d33e8a2` 평대 원거리 인지 | `95607b2` 병합 |
| 3 | `ea4f697` 원시 지도 관측 층 | `ef13007` 병합 |
| 4 | `8768a9e` 내리막 평대 경로 | `61f1f54` 병합 |
| 5 | `6351827` LocalPath 추종과 메시지 메타데이터 | `b9bda64` 병합 |
| 6 | `f01f2b6` 평대 정착 후 감속 | `8e563eb` 병합 |

미러 브랜치의 후속 common10 커밋은 제외했다. 지도 충돌에서는 원거리 확인 대기 기록과 평대 원거리 미검출 보호를 함께 유지했다. Judge는 내리막에서 기존 경로가 비어 있어도 평대 관측으로 LocalPath를 구성하며, 메시지 좌표 변환에 쓴 odom 자세와 비외삽 점 수를 함께 발행한다. 이 조합은 합성 평대 테스트에서 확인했다. 분리 노드의 지도 패치는 관측 출처를 전송하지 않으므로, 해당 경로 후보에는 관측 층을 가진 지도를 Judge가 읽는 단일 노드 구성이 필요하다.

제어 브랜치에 포함된 실물 정지 피치 보정은 `robot.yaml`의 `rest_pitch_auto: true`에서 기존 경사로 속도 판정을 바꿀 수 있었다. 보정은 `rule.hill_pitch_relative_to_rest: true`에서만 적용하도록 하고, 기본값은 `false`로 두었다. 정지 피치가 5°인 단위 테스트에서 보정이 항상 켜진 코드는 0.132 m/s, 기존 기본 판정은 0.120 m/s를 냈다. 통합 후 기본값은 0.120 m/s다. 기존 실행 YAML과 공식 트랙 world/model 원본에는 변경 사항이 없다.

## CPU 결과

| 검증 | 결과 |
|---|---|
| 패키지 전체 pytest | 239 통과, 1 건너뜀, 실패 0. 건너뛴 관측 지도 환경변수 테스트의 비교는 아래 두 로그로 별도 수행했다. |
| 미러 생성기 pytest | 2 통과, 실패 0. 두 pytest 호출에 각각 anyio 플러그인 이름 변경 경고 1개. |
| Rule, Judge 기본 출력 | `V3-NearRule640Hill/0001_decoy_0000` 초기 120프레임에서 각각 `0c1089f`와 일치. 경로 좌표, 종료 상태, 결승점, 복원점 수 및 Judge의 내부 LocalPath를 매 프레임 비교했다. |
| 제어 로그 재생 | 같은 입력으로 저장 스냅샷 64틱과 인지 로그 4,247틱을 비교했다. `(v,w)` 4,311/4,311틱 비트 일치. |
| 제어 순차 재생 | V10 로그 `tile_014` 1,698틱과 `tile_029` 1,784틱. `(v,w)` 3,482/3,482틱 비트 일치. 유효 경로 추종 3,457틱, 평대 84틱. |
| 원시 지도 | `crest_tiles/C_tile_002` 1,707프레임, `C_tile_009` 1,844프레임. `map_obs_layers=false`, `map_deck_far_confirm=0`에서 반환 사각형과 각 갱신 영역, 마지막 전체 배열의 `grid/seen/conf/near/pend/miss/hill_line` 7층이 일치. |

판단 SHA-256은 Rule `45f571156466022bef3d2b2802a2a5886659709a15a9cf1915dda3a9e3950cdc`, Judge `4117e6a3e44c731d5f461ed87196011d6242916549af3d6143a591c778a33dcf`다. Judge 출력 비교는 메시지 직렬화 전 단계다. 새 메시지 메타데이터는 ROS 모듈을 대신하는 테스트 객체로 검증했다. 원시 지도 시험은 기록된 BEV 입력을 사용했고 재생 중 복원층과 동결층은 양쪽 모두 미할당이었다. 두 제어 재생은 같은 경로 입력을 두 제어기에 넣었다.

## ROS Jazzy 재빌드

호스트에 `/opt/ros`, `ros2`, `colcon`이 없어 ROS 빌드와 DDS 실행은 안 돌림. `LocalPath.msg`의 `has_tracking_metadata`, `trackable_point_count`, `planning_odom_x/y/yaw`를 생성하려면 ROS Jazzy 환경에서 아래 명령을 실행한다. Judge 발행 노드와 LocalPath를 구독하는 단일 follower·분리 control 노드는 같은 새 인터페이스로 빌드하고 새 설치 환경을 불러와야 한다. `LineMapPatch.msg`에는 변경 사항이 없다. 새 Isaac·Gazebo 주행과 Jetson 실측은 안 돌림.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select line_follower_interfaces line_follower
source install/setup.bash
```

## 재현 명령

```bash
export CUDA_VISIBLE_DEVICES= OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
export PYTHONPATH=src/line_follower PYTHONDONTWRITEBYTECODE=1
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
lead=/home/rvlab/26_robotprogramming_project/experiments/results/lead

nice -n 19 "$p" -m pytest -q src/line_follower/test
nice -n 19 "$p" -m pytest -q experiments/worlds/test_gen_world_mirror.py
nice -n 19 "$p" -u experiments/eval/control_log_replay.py --baseline 0c1089f \
  --snapshots "$lead"/{corner34_rmap,snap_official,snap} \
  --perception "$lead"/descent_tiles/{E1_tile_050,E2_tile_030} \
  --params src/line_follower/config/rule.yaml experiments/isaac/params/v9_raw.yaml
nice -n 19 "$p" -u experiments/eval/control_step_replay.py --baseline 0c1089f \
  --params experiments/isaac/params/v10_hill_pathmap.yaml \
  "$lead"/v10_video/tile_{014,029}/perception_log
```

아래 셸 블록의 첫 줄로 임시 디렉터리를 만든다. 두 Python 블록을 그 안의 `planner.py`와 `map.py`에 순서대로 저장한 후 나머지 셸 명령을 실행한다.

```bash
verify_dir=$(mktemp -d)
git archive --format=tar --output="$verify_dir/base.tar" 0c1089f src/line_follower/line_follower
tar -xf "$verify_dir/base.tar" -C "$verify_dir"
PYTHONPATH="$verify_dir/src/line_follower:src/line_follower/test" \
  nice -n 19 "$p" "$verify_dir/planner.py" > "$verify_dir/baseline.txt"
PYTHONPATH=src/line_follower:src/line_follower/test \
  nice -n 19 "$p" "$verify_dir/planner.py" > "$verify_dir/integrated.txt"
diff -u "$verify_dir/baseline.txt" "$verify_dir/integrated.txt"

for log in "$lead"/crest_tiles/C_tile_{002,009}/perception_log; do
  PYTHONPATH=src/line_follower:experiments/planning nice -n 19 "$p" \
    "$verify_dir/map.py" "$verify_dir/src/line_follower/line_follower/line_map.py" "$log"
done
```

```python
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as NS

import cv2
import numpy as np

from line_follower import vision
from line_follower.perception.log import load
from line_follower.planning import make_planner
from test_planning_judge import Node


cv2.setNumThreads(1)
log = Path('experiments/planning_logs/V3-NearRule640Hill/0001_decoy_0000/perception_log')
meta, data = load(log)
grid = meta['grid']
vision.X_NEAR, vision.X_FAR, vision.Y_HALF = (grid[k] for k in ('x_near_m', 'x_far_m', 'y_half_m'))
vision.BH, vision.BW = grid['shape']
indices = np.flatnonzero(data['used'][:120])
assert len(indices) == 120
for name in ('rule', 'judge'):
    node = Node()
    params = dict(relink_radius=0.03, finish_min_dist=14.0, restore_mode='path')
    node.get_parameter = lambda k: NS(value=params[k])
    node.restorer = node.last_observation = None
    node.n_restored = 0
    node.rocking = False
    node.controller = NS(confirm_finish=lambda *_: None)
    planner = make_planner(name, node)
    digest = hashlib.sha256()
    for i in indices:
        node.pose, node.travel = tuple(data['pose'][i]), float(data['travel'][i])
        node.slope_state = 'descent'
        line, valid = (data[k][i].astype(np.uint8) * 255 for k in ('line', 'valid'))
        node.map.update(line, valid, node.pose)
        planner.replan()
        snapshot = (node.path, node.path_end, node.t_point, node.n_restored)
        digest.update(json.dumps((snapshot, getattr(planner, 'last_local', None))).encode())
    print(f'{name} {len(indices)} {digest.hexdigest()}')
```

```python
from pathlib import Path
from importlib.util import module_from_spec, spec_from_file_location
import json
import sys

import cv2
import numpy as np

from offline_eval import set_grid_env


base, log = map(Path, sys.argv[1:])
set_grid_env(json.loads((log / 'meta.json').read_text()))
from line_follower.line_map import LineMap
from line_follower.perception.log import SLOPE_CODES, load

cv2.setNumThreads(1)
spec = spec_from_file_location('line_follower._base_linemap', base)
baseline = module_from_spec(spec)
spec.loader.exec_module(baseline)
_, data = load(log)
options = dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_hill_elev=True)
ref = baseline.LineMap(**options)
trial = LineMap(**options, map_obs_layers=False, map_deck_far_confirm=0)
assert trial.src is trial.age is trial.hits is None
layers = ('grid', 'seen', 'conf', 'near', 'pend', 'miss', 'hill_line')
pairs = [(getattr(ref, key), getattr(trial, key), key) for key in layers]
assert all(old is not None and new is not None for old, new, _ in pairs)
assert ref.restored is trial.restored is ref.frozen is trial.frozen is None
slope_names = {code: name for name, code in SLOPE_CODES.items()}
indices = np.flatnonzero(data['used'])
assert len(indices)
for i in indices:
    line, valid, far = (data[k][i].astype(np.uint8) * 255 for k in ('line', 'valid', 'far'))
    params = dict(far_mask=far, slope=slope_names.get(int(data['slope'][i]), 'flat'),
                  elev=float(np.nan_to_num(data['elev'][i])))
    if 'add_only' in data:
        params['add_only'] = data['add_only'][i]
    pose = tuple(data['pose'][i])
    rect = ref.update(line, valid, pose, **params)
    assert trial.update(line, valid, pose, **params) == rect, i
    if rect is not None:
        y, x, h, w = rect
        window = np.s_[y:y + h, x:x + w]
        for old, new, key in pairs:
            assert np.array_equal(old[window], new[window]), (i, key)
for old, new, key in pairs:
    assert np.array_equal(old, new), key
print(f'{log.parent.name}: {len(indices)} frames, {len(layers)} raw layers matched')
```

## 폐루프 진단 로그 병합 후 재검증

`c05-closed-log`의 `518e1a1`을 `a617032`로 병합했다. `LF_CONTROL_LOG` 미설정이 기본이며, 로그를 켜면 단일·분리 노드의 판단과 제어를 기록한다. 충돌을 해결하면서 LocalPath 구독과 경로 만료 정지 로직을 유지했다. 제어 로그는 사용한 경로의 점 수와 길이, LocalPath를 사용할 때 적용한 `open` 종료 상태, 경로 만료로 정지한 틱의 `stale_path` 상태를 함께 기록한다. `path_stamp_ns`는 기존 LinePath 또는 단일 노드의 카메라 스탬프와 대조하는 용도다. `control_step_replay.py`는 기존 명령을 지원하며, `--out`을 지정하면 진단 로그를 켠 제어기도 대조하고 청크를 보존한다.

기본 옵션에서 위의 재현 명령과 판단·지도 스크립트를 동일한 입력으로 다시 실행했다.

| 검증 | 병합 후 결과 |
|---|---|
| 패키지 전체 pytest | 243 통과, 1 건너뜀, 실패 0. anyio 경고 1개. 건너뛴 환경변수 기반 지도 테스트가 다루는 기본 OFF 동등성은 아래 두 로그로 별도 확인했다. |
| 미러 생성기 pytest | 2 통과, 실패 0. anyio 경고 1개. |
| 판단 기본 출력 | `V3-NearRule640Hill/0001_decoy_0000` 초기 120프레임에서 Rule·Judge 각각 `0c1089f`의 SHA-256과 일치. |
| 제어 로그 재생 | 스냅샷 64틱과 인지 로그 4,247틱, 합계 4,311틱의 `(v,w)`가 `0c1089f`와 비트 일치. |
| 제어 순차 재생 | V10 `tile_014` 1,698틱과 `tile_029` 1,784틱, 합계 3,482틱의 `(v,w)`가 `0c1089f`와 비트 일치. |
| 원시 지도 | `C_tile_002` 1,707프레임, `C_tile_009` 1,844프레임. `0c1089f`와 반환 사각형, 매 갱신 영역 및 최종 전체 배열의 7층이 일치. |
| 진단 로그 활성 비교 | `decoy_0007` 1,728틱과 `decoy_0065` 1,921틱에서 기준·OFF·ON의 `(v,w)`가 3,649/3,649 비트 일치. 저장 제어 3,649행 및 판단 3,649행을 다시 읽었고, 저장 명령도 기준과 일치. |

추가로 조회 도구가 20초 근처의 제어 틱 3개를 출력했고, 환경변수 전달을 추가한 셸 스크립트는 `bash -n`을 통과했다. ROS 빌드 및 DDS 검증, Isaac·Docker 기동, Jetson 주행은 안 돌림.

```bash
unset LF_CONTROL_LOG
diag_dir=$(mktemp -d)
nice -n 19 "$p" -u experiments/eval/control_step_replay.py --baseline 0c1089f \
  --out "$diag_dir/logs" \
  experiments/planning_logs/V3-NearRule640Hill/{0008_decoy_0007,0066_decoy_0065}/perception_log
nice -n 19 "$p" experiments/eval/closed_loop_log_tool.py \
  "$diag_dir/logs/01_0066_decoy_0065" --relative --at 20.0 --window 0.06
nice -n 19 bash -n experiments/isaac/run_isaac_drive.sh
```

## 관측 층·현장 도구·두 접점 피치·Gazebo 진단·판단 후보 통합

| 순서 | 원본 | 병합 |
|---:|---|---|
| 1 | p14-map-layers `3ba3a81`, `9227ead` | `7bdc6245` |
| 2 | c08-field-kit `d36a1a1`, `737b7da` | `32316f32` |
| 3 | c09-two-contact `52d2b14`, `c255225`, `a480494` | `d25cbb51` |
| 4 | c10-gazebo-diag `c8b6c4d` | `acf7b2c3` |
| 5 | p22-farline-crossing `02cb767`부터 `688e442`까지 8개 | `611274af` |

지도 충돌은 평대 원거리 보호와 조회 시 대기 관측 만료를 함께 유지했다. 판단 충돌은 기본 T 판정 거리·종점과 후보 무시 정보 로그를 보존하고, 실험용 분기는 옵션을 켰을 때만 사용하도록 정리했다. 현장 도구의 시작 로그에 `finish_min_dist`가 표시된다. 원거리 복구·교차로 판단 후보, Isaac 두 접점 피치, Gazebo 작업별 인지 로그와 원시 지도 관측 층의 기본값은 기존과 같다. 기존 실행 YAML과 공식 world/model 원본에는 변경 사항이 없다.

### CPU 결과

| 검증 | 병합 후 결과 |
|---|---|
| 전체 pytest | `src/line_follower/test`와 `experiments`에서 **403 통과, 실패·건너뜀 0**, anyio 경고 1개. 첫 실행의 `plan_cases` 5개 설정 오류는 추적되는 인덱스에 대응하는 생성 맵이 워크트리에 없어 발생했다. 기존 생성 자료를 임시 링크한 뒤 재실행했고 링크는 제거했다. |
| Rule·Judge 기본 출력 | `V3-NearRule640Hill/0001_decoy_0000` 초기 120프레임과 `regress3/S_tile_027` 308프레임에서 각각 `0c1089f`와 동일한 경로·종료 상태·종점 및 Judge LocalPath 해시를 얻었다. V3 해시는 앞 절과 같다. |
| 기본 제어 `(v,w)` | `control_log_replay.py` 4,311/4,311틱, `control_step_replay.py` 3,482/3,482틱이 `0c1089f`와 비트 일치. |
| 원시 지도 | `crest_tiles/C_tile_002` 1,707프레임, `C_tile_009` 1,844프레임. 이전 재생 스크립트로 7층의 기본 OFF 일치를 확인했다. p14 pytest에서도 두 로그 각각에서 기준·기본·명시적 OFF·ON의 갱신 사각형과 7개 층을 대조해 모두 일치했다. |
| Isaac `drive_core` | `tile_004`의 기존 명령으로 기준 `0c1089f`와 비교했다. 미설정과 명시적 `off` 각각 1,466/1,466틱에서 renderer 입력 `(x,y,z,pitch,yaw)` 비트 일치. 두 접점 활성 단위 테스트 별도 실행 17개 통과. |

`S_tile_027` 해시는 Rule `474513ae549bdf6e30d4fea37e63d5ec19b2b98c486d285496abeffd8395100f`, Judge `6f54ada3e8d478370c6d60f995265a59e2ab7cb8a3086ddfa6557f2ac8bc8eb4`다. Isaac 자세 해시는 두 OFF 설정 모두 `9ff4b92f79131b9a1cdae0f61dbaa209f6df4fb0f77458773b2beadb86a984a7`이다. `bash -n experiments/isaac/run_isaac_drive.sh`도 통과했다.

`LocalPath.msg`에 `turn_request`가 추가됐다. ROS Jazzy에서 `line_follower_interfaces`와 `line_follower`를 함께 재빌드하고 발행·구독 노드에서 같은 설치 환경을 사용해야 한다. 호스트 ROS 빌드와 DDS, 신규 Isaac·Gazebo 폐루프, 실물 검증은 안 돌림.

### 재현 명령

기본 제어 2종·V3 판단·원시 지도 OFF 비교는 앞의 재현 명령에서 같은 입력을 사용한다. 아래 블록은 전체 pytest, 관측 층 ON/OFF, `S_tile_027` 판단 및 Isaac 자세 검증을 재현한다. `S_tile_027` 재생은 인접 p16 `6d3e084d`의 로그 리더와 p00 `00800e7b`의 실패 목록을 읽었다.

```bash
set -e
export CUDA_VISIBLE_DEVICES= OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
export MKL_NUM_THREADS=1 PYTHONPATH=.:src/line_follower PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg
unset LF_CONTROL_LOG ISAAC_PITCH_MODEL ISAAC_NOISE
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
main=/home/rvlab/26_robotprogramming_project
lead="$main/experiments/results/lead"
verify_dir=$(mktemp -d)
mkdir "$verify_dir/0c1089f"
nice -n 19 git archive --format=tar --output="$verify_dir/base.tar" 0c1089f \
  src/line_follower experiments/isaac
nice -n 19 tar -xf "$verify_dir/base.tar" -C "$verify_dir/0c1089f"
baseline_map="$verify_dir/0c1089f/src/line_follower/line_follower/line_map.py"

(
  decoy=experiments/worlds/suites/decoy1000
  cases=experiments/worlds/suites/plan_cases/maps
  test ! -e "$decoy" && test ! -e "$cases"
  ln -s "$main/$decoy" "$decoy"
  ln -s "$main/$cases" "$cases"
  trap 'unlink "$decoy"; unlink "$cases"' EXIT
  LF_OBS_REPLAY_LOG="$lead/crest_tiles/C_tile_002/perception_log" LF_OBS_BASELINE="$baseline_map" \
    nice -n 19 "$p" -m pytest -q -s src/line_follower/test experiments
)
LF_OBS_REPLAY_LOG="$lead/crest_tiles/C_tile_009/perception_log" LF_OBS_BASELINE="$baseline_map" \
  nice -n 19 "$p" -m pytest -q -s \
  src/line_follower/test/test_linemap_obs_layers.py::test_observation_layers_replay

args=(--lead "$lead" --p16 ../p16-uturn-erase
      --failure-source ../p00-failure-map/experiments/reports/failure_map.md
      --history "$verify_dir" --select '^failure/regress3/S_tile_027$' --variants off,judge)
env -u PYTHONPATH FARLINE_RUNTIME_ROOT="$verify_dir/0c1089f" nice -n 19 "$p" \
  experiments/eval/farline_crossing_replay.py "${args[@]}" --out "$verify_dir/base"
env -u PYTHONPATH -u FARLINE_RUNTIME_ROOT nice -n 19 "$p" \
  experiments/eval/farline_crossing_replay.py "${args[@]}" --out "$verify_dir/integ"
nice -n 19 "$p" -c 'import json, sys
from pathlib import Path
root = Path(sys.argv[1])
base, integ = [json.loads((root / name / "failure__regress3__S_tile_027.json").read_text())
               for name in ("base", "integ")]
assert base["frames"] == integ["frames"] == 308
for key in ("off", "judge"):
    assert base["variants"][key]["sha256"] == integ["variants"][key]["sha256"]
    print(key, base["frames"], base["variants"][key]["sha256"])' "$verify_dir"

nice -n 19 "$p" -m pytest -q experiments/isaac/tests/test_two_contact_pitch.py
nice -n 19 bash -n experiments/isaac/run_isaac_drive.sh
# 아래 Python 블록을 "$verify_dir/isaac_pose.py"로 저장한 뒤 실행한다.
nice -n 19 "$p" "$verify_dir/isaac_pose.py" "$main"
```

```python
import bisect
import csv
import hashlib
import importlib.util
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import types

from experiments.isaac import drive_core as new

repo = Path(sys.argv[1])
map_path = repo / "experiments/worlds/suites/tiles60/maps/tile_004.json"
log_path = repo / "experiments/results/lead/tiles_sanity/05_01/telemetry.csv"
base = types.ModuleType("experiments.isaac._drive_core_0c1089f")
base.__file__ = new.__file__
sys.modules[base.__name__] = base
code = subprocess.check_output(["git", "show", "0c1089f:experiments/isaac/drive_core.py"])
exec(compile(code, new.__file__, "exec"), base.__dict__)

with log_path.open() as f:
    rows = [(float(r["t"]), float(r["cmd_v"]), float(r["cmd_w"])) for r in csv.DictReader(f)]
rows = [r for r in rows if all(math.isfinite(x) for x in r)]
times = [r[0] for r in rows]
commands = []
for tick in range(math.floor(times[-1] * new.HZ) + 1):
    idx = bisect.bisect_right(times, tick / new.HZ) - 1
    commands.append(rows[idx][1:] if idx >= 0 else (0., 0.))

def replay_commands(core):
    class Peer:
        def sendall(self, data):
            pass

        def recv_into(self, buffer):
            buffer[:] = core.COMMAND_PACKET.pack(core.COMMAND_MAGIC, self.tick, *commands[self.tick])
            return len(buffer)

    class FullTrace:
        def observe(self, now, x, y):
            return "trace end" if peer.tick == len(commands) - 1 else None

    peer = Peer()
    poses = []
    track = core.load_map(str(map_path))
    rgb = bytes(core.FRAME_BYTES)

    def render(pose, tick):
        peer.tick = tick
        poses.append(pose)
        return rgb

    assert core.drive(peer, render, track.start, track.ramps, FullTrace(),
                      clearance=track.clearance) == "trace end"
    return poses

def pose_bytes(poses):
    return b"".join(struct.pack("!5d", p.x, p.y, p.z, p.pitch, p.yaw) for p in poses)

for key in ("ISAAC_PITCH_MODEL", "ISAAC_NOISE", "ISAAC_MAX_V", "ISAAC_MAX_W",
            "ISAAC_CASTER_X", "ISAAC_CASTER_GAP"):
    os.environ.pop(key, None)
legacy_poses = replay_commands(base)
legacy = pose_bytes(legacy_poses)
for mode in (None, "off"):
    if mode is not None:
        os.environ["ISAAC_PITCH_MODEL"] = mode
    poses = replay_commands(new)
    assert pose_bytes(poses) == legacy
    print(mode, len(rows), len(poses), hashlib.sha256(legacy).hexdigest())
print("command trace range", times[0], times[-1], "z", min(p.z for p in legacy_poses),
      max(p.z for p in legacy_poses), "pitch", min(p.pitch for p in legacy_poses),
      max(p.pitch for p in legacy_poses))
```

## 인지 통합과 판단·제어 제안 분리

오너 지시에 따라 `0c1089f`에서 두 브랜치를 쌓고, `integ/20261202`의 `8614844c`를 변경 선별의 원본으로 사용했다. 제안의 코드·테스트 스냅샷 `c0b429c1`은 원본 `8614844c`와 파일 내용이 동일하다. 이 절은 양쪽 브랜치에 동일하게 반영했다.

| 브랜치 | 반영 범위 |
|---|---|
| `integ-perception/20261202` | 평대 원거리 인지, 원시 지도 관측 층·대기 조회, 공유 노드의 인지 파라미터 선언·설정 로그, 평가·시뮬레이션 하네스와 현장 도구, 문서. 폐루프 분석 도구는 기존 파일을 독립적으로 읽으며, 제어 재생의 기본 OFF 비교를 실행할 수 있다. |
| `integ-proposal/20261202` | 내리막 평대 판단·원거리 및 교차로 후보, LocalPath 추종·속도 및 회전 제어, 정착 평대 감속, LocalPath 메시지와 발행·구독 노드, 폐루프 런타임 기록, 종점 안내 로그, 관련 시험과 실험용 제어 YAML. 팀 PR #16과 인터페이스를 조율할 때 이 브랜치를 사용한다. |

인지 브랜치의 `node_core.py`에서 추가한 선언과 설정 기록 항목은 `map_deck_far_confirm`, `map_obs_layers`, `map_obs_pending_max_age`, `deck_far_crossline`이다. 최초 분리 커밋의 설정 키 편집 실수는 후속 커밋으로 수정한 뒤 아래 검증을 돌렸다. 인지 브랜치의 평가 도구 `control_step_replay.py --out`은 제안의 폐루프 기록 기능이 필요한 모드다. 문서의 이전 통합 실험 수치는 당시 스냅샷을 설명한다.

### 인지 브랜치 변경 범위 확인

전체 `git diff --stat`은 **42개 파일**을 나열한다. 이 중 판단·제어 패키지, 공유 follower 노드, 분리 노드, ROS 인터페이스와 기본 실행 YAML의 변경은 **0개**다. 아래 제한 diff는 출력이 비며 두 번째 명령은 종료 코드 0이다.

```bash
git diff --stat 0c1089f integ-perception/20261202
git diff --exit-code 0c1089f integ-perception/20261202 -- \
  src/line_follower/line_follower/{planning,control,follower_node.py,split} \
  src/line_follower_interfaces src/line_follower/config \
  src/line_follower_bringup/{worlds,models}
git diff --exit-code 8614844c integ-proposal/20261202 -- . \
  ':(exclude)experiments/reports/integration_20261202.md'
git merge-base --is-ancestor integ-perception/20261202 integ-proposal/20261202
```

### 두 브랜치의 CPU 검증

| 확인 항목 | 인지 | 제안 |
|---|---|---|
| pytest 전체 `src/line_follower/test experiments` | 339 통과 | 403 통과 |
| 기본 Rule·Judge 대 `0c1089f` | 두 플래너 각각 V3 120프레임 및 `S_tile_027` 308프레임 일치 | 동일 |
| 기본 제어 `(v,w)` | `control_log_replay.py` 4,311틱, `control_step_replay.py` 3,482틱 비트 일치 | 동일 |
| 원시 지도 대 `0c1089f` | `C_tile_002` 1,707프레임, `C_tile_009` 1,844프레임에서 7개 층 일치 | 동일 |
| Isaac 두 접점 피치 기본 OFF | 미설정과 명시적 `off` 각각 1,466틱의 `(x,y,z,pitch,yaw)` 비트 일치 | 동일 |

두 pytest 실행 모두 실패·건너뜀 0개, anyio 경고 1개였다. 전체 pytest에 `C_tile_002`의 관측 층 ON/OFF 비교를 포함했다. 두 브랜치 모두 `bash -n experiments/isaac/run_isaac_drive.sh`를 통과했고, 인지 브랜치의 독립 조회 도구는 기존 로그에서 20초 근처의 제어 틱 3개를 출력했다. 기록 재생은 앞 절의 명령과 입력을 동일하게 사용했다. 제안의 LocalPath 메시지를 실제로 쓰려면 팀 PR #16과 조율한 뒤 ROS Jazzy에서 발행·구독 노드를 함께 빌드해야 한다. ROS·DDS, 신규 폐루프 및 실물 검증은 안 돌림.

### 커밋 제목의 파트 표기 제안

| 접두어 | 범위 | 예시 |
|---|---|---|
| `[P]` | 인지, 카메라·BEV·센서 파라미터 | `[P] Add optional deck far-line processing` |
| `[M]` | 지도 저장·조회·원시 층 | `[M] Expire pending observations on read` |
| `[J]` | 판단과 경로 생성 | `[J] Guard turn requests after descent` |
| `[C]` | 제어, 속도·조향·추종 | `[C] Add a settled deck speed limit` |
| `[T]` | 실험 도구, 테스트·하네스 | `[T] Add per-job perception logging` |
| `[D]` | 문서·보고서 | `[D] Record split-branch verification` |
| `[I]` | 통합, 메시지·공유 노드 경계 | `[I] Update the shared LocalPath contract` |

한 변경이 둘 이상의 파트에 걸치고 따로 검증하기 어렵다면 `[P][M]`처럼 관련 접두어를 붙인다.
