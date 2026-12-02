# raw_map 관측 층 (인지 후보 4)

`map_obs_layers: true`로 생성한 raw `LineMap`을 사용한다. ROS 파라미터 및 `LineMap` 생성자의 기본값은 `false`다. 오프라인에서는 `LineMap(map_obs_layers=True, ...)`로 생성하고 기록된 프레임의 `pose`, `slope`, `elev`를 `update()`에 넘긴다. 모든 좌표 인자는 기존 지도와 같은 odom 미터 좌표다.

| 층 | 인코딩 | 읽기 함수 |
|---|---|---|
| `src` | `uint8`. 0 없음 또는 미등록 관측 상태, 1 평지, 2 오르막, 3 꼭대기, 4 내리막. 마지막으로 받아들인 양성 관측의 프레임 상태 | `source(x, y)`, 미할당 및 지도 밖은 0 |
| `age` | `uint8`. 0–253은 마지막 양성 관측 또는 원거리 대기 관측의 지도 갱신 번호 mod 254, 254는 관측 없음, 255는 순환 스탬프 만료 | `observation_age(x, y)`, 최근 확정 관측으로부터 지난 갱신 횟수 0–127. 관측 없음, 미할당 및 지도 밖은 `None` |
| `hits` | `uint8`. 선이 유지되는 동안 채택된 양성 관측 수, 255에서 포화. 대기 중인 관측은 제외하고 확인을 통과해 선을 쓴 프레임부터 센다 | `observation_hits(x, y)`, 미할당 및 지도 밖은 0 |
| 원거리 대기 | 빈 raw 칸의 `age` 스탬프와 기존 `pend` 카운터로 조회. 원거리 확인 규칙에 의해 보류된 양성 관측 및 그 최신성 | `pending(x, y)`는 유효한 후보의 횟수 또는 0. `pending_age(x, y)`는 후보의 최근 관측 이후 갱신 수 또는 `None` |
| 관측 확실성 | 거리 기반 관측 신뢰도 × 반복 관측 가중치 × 최신성 가중치 | `certainty(x, y)`, 0–1. raw 선 및 양성 관측이 있어야 양의 점수를 반환 |

가장 최근에 채택된 관측이 출처를 갱신한다. add-only로 채택된 새 선도 관측에 포함된다. raw 선의 삭제나 경사로 옆 오검출 정리 때 해당 칸의 출처·시간·횟수를 지운다. 내리막 시야가 해당 칸을 다시 확인하지 않으면 출처와 횟수는 유지된다. 나이는 지도 범위 안에서 처리한 `update()` 호출 단위이며, 지도가 갱신되지 않는 동안 멈춘다. 127회마다 재사용할 스탬프 범위를 만료 처리해 같은 번호가 돌아와도 이전 선의 나이가 갑자기 젊어지지 않는다.

`map_obs_pending_max_age`로 대기 후보를 조회할 수 있는 최대 갱신 횟수 N을 설정한다. 0은 `map_far_confirm`을 사용(상한 127)하며, 1–127은 직접 지정이다. 예를 들어 확인 횟수 3의 기본 설정에서는 세 번째 갱신까지 유효하고 네 번째 갱신에 조회에서 사라진다. 같은 칸에서 새 양성 관측이 들어와도 여전히 확인 대기 중이면 대기 나이는 0으로 갱신된다. 내부 `pend`는 기존 규칙에 따라 누적되므로 재관측 프레임에서 바로 선이 확인될 수 있다. 이때 `pending()`은 0을 반환하고 확정 관측 접근자로 읽을 수 있다.

확실성은 legacy에서 `conf / 255`를 사용한다. `conf`는 전방 거리 0.45 m까지 1.0, 이후 1.6 m의 0.35까지 선형 감쇠하는 점수를 8비트로 저장한다. far-band 관측에는 0.6 배율을 적용한다. log-odds 모드의 기초값은 sigmoid posterior다. 기초값에 `0.5 + 0.5 * min(hits, 4) / 4`와 `1 - 0.5 * age / 127`을 곱한다. 여기서 `age`는 `observation_age()` 반환값이다. 이 값은 거리·반복 관측·최신성을 반영한 휴리스틱 점수이며 속도 정책과 임계값은 판단 재생으로 검증할 항목이다. 실제 관측 거리는 별도 층에 저장하지 않는다.

## 내리막 재생과 분리 노드

같은 로그의 `used` 프레임을 순서대로 재생하고 내리막 구간에서 경로 후보별 `source`, `observation_age`, `observation_hits`, `certainty`를 조회한다. `source == 3`이면 마지막으로 반영된 관측이 꼭대기에서 왔다는 뜻이다. 평지나 내리막에서 다시 확인된 경우 출처가 새 상태로 바뀐다. `pending > 0`인 칸은 아직 raw 선으로 확정되기 전의 후보로 확인할 수 있다.

단일 프로세스, 오프라인 재생, 분리 기동의 raw 지도 작성자 `map_node`에서 층을 기록한다. 현재 고정형 ROS `LineMapPatch.msg`로 받는 `planning_node` 지도에는 관측 층이 없다. 분리 노드 확장안은 플래그가 켜졌을 때만 raw 지도와 같은 odom 범위의 관측 패치를 별도 토픽에 보내는 것이다. 패치에는 사각형 범위, 지도 재생성 세대, 단조 증가 갱신 번호, 카메라 스탬프 및 row-major `src`, `hits`, 송신 시점의 포화된 확정 관측 나이, 유효한 `pending` 카운트와 대기 나이를 싣는다. 수신기는 카메라 스탬프로 raw 패치와 짝지어 적용하고, 갱신 번호로 보유 칸의 나이와 대기 만료를 계산한다. 기존 full 패치에 대응하는 관측 전체 스냅샷으로 재동기화한다. 이 전송안은 구현 전 제안이다.

## CPU 재생 검증

`crest_tiles/A_tile_056`의 기록된 BEV·유효 마스크로 `used` 1,540프레임을 재생했다. `topline_diag.py`와 같이 `map_near_priority=True`, `map_near_margin=0`, `map_far_confirm=3`, `map_hill_elev=True`로 `LineMap.update()`를 호출했다. 커밋 `2fc8392`의 변경 전 구현, 플래그 생략, 명시적 off, on의 반환 사각형이 일치했다. 네 설정의 각 프레임 갱신 영역과 마지막 전체 지도에서 `grid/seen/conf/near/pend/miss/hill_line` 7개 층이 비트 단위로 일치했다. 이전 구현 `3ba3a81`에 같은 검사를 적용했을 때 처음 발견된 차이는 로그 프레임 인덱스 386의 `pend`였다.

| 설정 | 평균 ms/update | p50 | p95 |
|---|---:|---:|---:|
| 변경 전 `2fc8392` | 1.534 | 1.460 | 2.330 |
| 플래그 생략 | 1.519 | 1.488 | 2.305 |
| off | 1.545 | 1.474 | 2.279 |
| on | 1.919 | 1.803 | 2.802 |

on–off 차이는 평균 +0.374 ms, p50 +0.329 ms, p95 +0.523 ms다. 옵션 배열의 합계는 off 0 B, on 17,280,000 B(17.28 MB, 16.48 MiB)다. 메모리 수치는 고정 배열의 `nbytes` 합으로, 프로세스 RSS는 별도 측정하지 않았다. CPU/OpenCV 1스레드, `nice -n 19`에서 프레임마다 네 설정의 실행 순서를 번갈아 바꾸며 `update()` 호출만 측정했다.

```bash
git show 2fc8392:src/line_follower/line_follower/line_map.py > /tmp/p14-line-map-2fc8392.py
nice -n 19 env PATH=/home/rvlab/miniforge3/envs/lf_b_dl/bin:$PATH \
  PYTHONPATH=src/line_follower OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1 \
  LF_OBS_REPLAY_LOG=/home/rvlab/26_robotprogramming_project/experiments/results/lead/crest_tiles/A_tile_056/perception_log \
  LF_OBS_BASELINE=/tmp/p14-line-map-2fc8392.py \
  python3 -m pytest -q -s src/line_follower/test
```

전체 출력 요약은 `169 passed, 1 warning in 37.95s`다. 경고는 환경의 anyio pytest 플러그인에서 발생한 이름 변경 예고다.

ROS 기동, Jetson 실측과 주행 시뮬레이션은 안 돌림.
