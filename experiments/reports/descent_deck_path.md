# 하강 중 덱 관측선 추적

`judge:descent_deck_path` 또는 `judge:descent_deck_path=1`로 켠다. 단일 노드에서는 인지 설정 `map_obs_layers: true`도 필요하다. 하강 여부는 IMU 기반 `slope_state == 'descent'`로 판정한다. 결승 접근 중에는 기존 LocalPath를 사용한다.

차축 또는 현재 경로의 앞 0.36 m에서 덱 선에 접속한다. 2 cm씩 전진하며 각 예상 위치 양옆 2 cm 안에서 연속된 덱 관측 띠의 중앙을 고른다. 10 cm 이상 이어질 때만 최대 약 1.3 m까지 사용하며, 증거가 끊기는 곳에서 멈춘다. 어댑터는 읽기 전용 `source(x, y) == 3`, `certainty(x, y)`를 사용한다. 미확정 셀, 양의 유한 신뢰도가 없는 셀, 출처를 읽을 수 없는 지도는 기존 경로 계산으로 돌아간다.

덱 점은 메시지의 MEMORY 점으로 발행하고 신뢰도에 셀의 certainty를 사용한다. 속도 상한은 덱 경로의 제동·곡률 상한에 `0.5 + 0.4 × min(certainty)`를 곱한다. 덱 추적이 발동한 메시지는 250 ms 유효하다. 적용 범위는 Judge의 `/lf/local_path`이며, 현재 제어 노드가 읽는 경로는 `/lf/path`다. 기존 제어기의 실제 감속은 이 시험 범위에 포함되지 않는다.

## 확인 결과

- 패키지와 기존 오프라인 평가 테스트를 합쳐 193개 통과했다. 경고 1개는 환경의 pytest 플러그인에서 발생했다.
- `V3-NearRule640Hill/0001_decoy_0000` 초기 120프레임에서 변경 전 `bc9c33f`의 SHA-256과 Rule·Judge 기본 출력을 각각 대조해 모두 일치했다. 바이트 비교 대상은 경로 좌표, 종료 상태, 결승점, 복원점 수와 Judge의 LocalPath 점·출처·신뢰도·속도 상한이다. 명시적 off와 레이어 없는 on도 기본 Judge와 동일했다.
- 합성 지도에서는 기본 경로의 관측선이 0.22 m에서 끊겼고 on은 덱 출처를 따라 `(0.899, 0.252)` m까지 48점을 냈다. 속도 상한은 기본 0.250 m/s, certainty 0.5에서 0.175 m/s, 0.8에서 0.205 m/s였다. on의 외삽점은 0개였다.
- 레이어 없는 `crest_tiles/A_tile_017`을 재생해 1,532/1,532프레임에서 on/off가 일치했다. 로그의 IMU 하강 상태는 64프레임이었다. GT 하강 구간에서는 양쪽 53/53 유효, 프레임별 경로 오차 평균 0.490 cm·p95 0.513 cm였다. 직후 0.5 m에서는 양쪽 59/59 유효, 평균 0.734 cm·p95 2.196 cm였다.
- 레이어를 켠 재생은 `p14-map-layers`의 `ea4f697`을 읽기 전용으로 불러와 실행했다. `A_tile_017`은 GT 하강 53프레임 중 26프레임의 출력이 달라졌고, 유효 경로는 53/53으로 같았다. 하강 오차 평균은 0.490→0.460 cm, p95는 0.513→0.507 cm였다. 직후 구간은 59/59 유효였고 출력이 일치했다. `A_tile_056`은 맵에 경사로가 없어 하강 지표에서 제외했다.
- `A_tile_031`에서도 하강 53프레임 중 26프레임의 출력이 달라졌고, 양쪽 모두 53/53 유효였다. 하강 오차 평균은 0.622→0.499 cm, p95는 0.679→0.679 cm였다. 직후는 양쪽 59/59 유효였으나 오차 평균 4.582 cm·p95 16.995 cm가 남았다. 이 로그에서는 GT 하강 직후에 옵션이 발동하지 않았다.
- `hills_var60`의 `VA_hillv_0000`도 하강 53프레임 중 26프레임의 출력이 달라졌고, 양쪽 모두 53/53 유효였다. 하강 오차 평균은 0.751→0.693 cm, p95는 0.783→0.777 cm였다. 직후는 양쪽 70/70 유효였고 오차 평균 1.619 cm·p95 2.714 cm로 동일했다.
- `VA_hillv_0018`은 GT 하강까지 도달한 로그 프레임이 0개였다. IMU 하강 상태는 740프레임으로, 경사 상태와 GT 구간을 따로 집계했다.

하강에 도달한 세 맵에서 관측된 오차 개선 폭은 평균 0.030–0.124 cm였고, 유효 경로율은 양쪽 159/159로 동일했다. GT 하강 직후 188프레임에서도 양쪽 출력이 일치했다. 속도 배율은 합성 테스트로 확인한 실험용 값이며, 이 리플레이는 기록된 차축 자세를 사용하므로 감속에 따른 주행 품질은 평가할 수 없다.

## 재생 방법

`replay_descent_deck.py`는 기존 `offline_eval.py`의 BEV 설정, 가상 노드, GT 좌표변환과 채점 함수를 사용한다. 같은 로그의 `used` 프레임, line/valid/far, odom, slope, elevation으로 지도를 한 번 갱신하고, 같은 지도를 두 Judge 설정이 읽는다. 출처 레이어 설정이 등록된 소스에서는 두 설정 모두 켠다. Isaac direct 로그에서는 `trajectory.npy`의 시뮬레이션 시간과 GT 진행 거리를 사용한다. 일반 판단 로그는 `job.json`의 원점과 odom으로 진행 거리를 근사한다. 맵의 `ramps`에서 `s0 + up + deck`부터 `down` 길이를 하강으로, 그다음 0.5 m를 하강 직후로 분류한다. GT는 채점에만 쓴다.

각 구간에서 차축으로부터 0.15 m 이내에 시작하는 0.05 m 이상의 비외삽 LocalPath를 유효로 센다. 유효한 각 프레임의 앞 0.30 m에서 경로 점별 GT 선분까지의 최대 횡오차를 구하고 평균과 p95를 낸다. 두 설정 모두 유효한 프레임의 on−off 평균도 함께 낸다. 무효 프레임 수는 분모에 들어가며 오차 통계에서는 제외한다.

전체 배치 평가에서는 `crest_tiles`의 경사로가 있는 `tiles60` 로그와 `hills_var60` 로그를 동일 맵·시드 단위로 짝지어 재생한다. `has_source_accessor`, IMU 하강 프레임 수와 옵션 적용에 따른 출력 차이를 먼저 확인하고, 지표는 로그별로 집계한다. 현 로그에는 `add_only`와 freeze 이벤트가 없어 지도 재구성에는 그 차이가 남는다. 분리 노드는 아직 출처 레이어를 받는 지도 패치가 없어 기존 LocalPath를 사용한다. 전체 배치, ROS 메시지 통합 실행, 폐루프 주행은 안 돌림.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
PYTHONPATH=src/line_follower:experiments/planning nice -n 19 "$p" -m pytest -q \
    src/line_follower/test experiments/planning/test_offline_eval.py
nice -n 19 "$p" experiments/planning/replay_descent_deck.py \
    /home/rvlab/26_robotprogramming_project/experiments/results/lead/crest_tiles/A_tile_017 \
    --params src/line_follower/config/rule.yaml
git diff --check
```

병합 전 실제 레이어 재생은 아래처럼 판단 패키지만 이 워크트리에서 읽어 실행했다. 병합 후에는 위의 기본 재생 명령에 로그 경로를 바꿔 동일 평가를 실행할 수 있다.

```bash
lead=/home/rvlab/26_robotprogramming_project/experiments/results/lead
perception=/home/rvlab/orca/workspaces/26_robotprogramming_project/p14-map-layers/src/line_follower
for run in crest_tiles/A_tile_{017,031,056} hillview_tiles/VA_hillv_{0018,0000}; do
    PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=experiments/planning LF_SRC="$perception" \
        OPENCV_FOR_THREADS_NUM=1 nice -n 19 "$p" -c '
import importlib.util
import json
from pathlib import Path
import sys
import replay_descent_deck as replay

run = Path(sys.argv[1])
replay.set_grid_env(json.loads((run / "perception_log/meta.json").read_text()))
import line_follower
plan = Path("src/line_follower/line_follower/planning")
name = "line_follower.planning"
spec = importlib.util.spec_from_file_location(name, plan / "__init__.py", submodule_search_locations=[str(plan)])
module = importlib.util.module_from_spec(spec)
sys.modules[name] = line_follower.planning = module
spec.loader.exec_module(module)
print(json.dumps(replay.replay(run, "src/line_follower/config/rule.yaml"), indent=2))
' "$lead/$run"
done
```
