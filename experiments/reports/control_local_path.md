# LocalPath 제어 연결과 경로 손실

작업 브랜치는 `lead-control`이다. `nice -n 19 git merge --no-edit 0c1089f`로 지정된 `dev/two-track` 기준을 병합했다. 병합 직후 제어 기준은 `2d7f5ce`다. 판단팀의 검토 `8768a9e:experiments/reports/local_path_to_control.md`를 읽고 만료, 좌표 고정, 외삽, 제동 순서에 반영했다.

아래는 1단계 구현 기록이다. 현재 외삽 경계와 자세 정합 계약은 마지막 절에 있다.

## 설정과 동작

| 시작 설정 | 기본 | 활성 동작 |
|---|---|---|
| `control_path_source` | `path` | `local_path`면 유효한 Judge 후보의 점을 추종하고 유효한 점이 두 개 미만이면 기존 경로로 복귀한다. |
| `control_use_speed_limit` | `false` | 유효한 Judge 메시지의 선속도 상한을 적용한다. `path` 기하를 유지하고 상한만 켤 수 있다. |
| `control_path_timeout_s` | `0.0` | 양수로 켜면 사용 가능한 LocalPath 기하가 없고 기존 경로의 입력 시각이 설정치만큼 오래됐을 때 `(v,w)=(0,0)`을 발행한다. |

단일 `follower_node`와 분리 `control_node`가 같은 제어 틱을 쓴다. 앞의 두 설정 중 하나를 켜면 `/lf/local_path`를 reliable QoS로 구독한다. 단일 노드는 재계획 직전의 현재 odom 자세를 저장한다. 분리 노드는 `/lf/pose` 이력에서 발행 시각 이전 100 ms 안의 마지막 샘플을 기준으로 사용한다. 한 번 odom으로 옮긴 점은 매 틱 현재 자세로 변환하고 차축이 지나간 점을 빼고 쓴다. 분리 노드에 추정 오차가 남는다. LocalPath에는 판단 노드가 실제로 참조한 자세 또는 그 자세 스탬프가 없어서 DDS 도착 순서에 따라 같은 자세를 선택하는지 보장할 수 없다.

현재 Judge는 `base_link` 프레임으로 발행한다. 0 만료, 미래 스탬프, 만료 경과, 좌표·신뢰도·상한이 유효하지 않은 패킷은 소비하지 않는다. 명시 만료가 길어도 발행 후 최대 250 ms만 사용한다. 역순 패킷은 기존 후보를 덮어쓰지 않는다. 입력 시계가 뒤로 가면 캐시를 비운다. 소스가 바뀌면 PID를 초기화한다.

현행 프로토콜에서는 외삽 접미부와 낮은 certainty의 지도 기억을 동일한 `MEMORY_UPDATED`로 보낸다. 현재 Judge 외삽의 신뢰도가 최대 0.4이므로 처음 `MEMORY_UPDATED` 신뢰도 ≤0.4인 점부터 나머지 기하를 보수적으로 제외한다. 이 결정으로 실제 낮은 certainty 덱 관측도 빠질 수 있다. 사용 가능한 앞부분이 부족하면 기존 기하로 복귀하며, 상한 옵션이 켜졌으면 유효한 메시지의 상한은 별도로 사용한다. 정확한 구분에는 발행 계약에 추종 가능 점 수 또는 외삽 경계를 담아야 한다.

LocalPath에 `end_state`가 없으므로 선택된 기하에는 기존 open 경로 제동을 적용한다. 결승점은 기존 경로에서 래치하고, 결승 접근에는 기존 기하를 쓴다. 속도 상한은 Rule의 기존 속도 프로파일, 경사, 곡률, 종점, 가속 계산을 거친 뒤 추종점과 조향을 계산하기 전에 적용한다. 흔들림 감속이나 학습 residual이 상한을 다시 넘지 않도록 발행 직전에도 제한한다. `v_min`보다 작은 상한과 0을 허용한다. 출발 대기와 결승 정지가 우선한다. [공통 틱](../../src/line_follower/line_follower/node_core.py) · [후보 입력](../../src/line_follower/line_follower/control/local_path.py) · [Rule 제어](../../src/line_follower/line_follower/control/rule.py)

설정 예시는 기존 전체 파라미터 파일의 `follower_node.ros__parameters`에 해당 키를 추가하는 방식이다. 같은 파일을 단일 시뮬레이션의 `params:=` 또는 분리 시뮬레이션의 `params_file:=`에 준다. 이 브랜치의 발행 동작은 예를 들어 `planner: "judge:shape_path"`에서 명시 만료를 제공한다. 판단팀의 후속 덱 구현을 합친 뒤 덱 후보만 확인할 때는 `planner: "judge:descent_deck_path"`를 사용한다.

## 기존 경로 손실 처리

| 입력 상태 | 기존 제어 |
|---|---|
| 자세가 없음 | 새 명령을 발행하지 않는다. 출발 대기 중이거나 종료 래치가 켜져 있으면 해당 틱에서 0을 발행한다. |
| 프루닝 후 0점 또는 1점 | PID를 리셋하고 이전 `v_cmd × dt`를 `blind`에 더한다. `dt`는 첫 틱 20 ms이고 이후 0–50 ms로 제한한다. 누적치가 `search_creep` 기본 0.35 m 미만이면 `v_min` 기본 0.06 m/s로 직진한다. 한도를 넘으면 정지하고 `+0.8 rad/s`로 왼쪽 회전한다. 기존 `search_follow_turn`을 켜면 마지막 `abs(w)>0.05` 방향을 사용한다. 로봇이 실제로 구른 거리 대신 명령값을 적분한다. 탐색 시간·회전 횟수 한도는 없다. |
| 짧지만 2점 이상 | 일반 추종을 계속하고 `blind`를 0으로 리셋한다. open 경로의 제동 후보 속도는 `sqrt(v_min² + 2 a_dec max(0, s - 0.10 m))`다. `s`에는 차축에서 첫 점까지의 거리와 제어기에서 집계한 경로 길이가 들어간다. 통상 속도 감소는 틱당 `1.0 × dt` m/s로 제한된다. 속도에 맞춘 lookahead에 점이 없으면 마지막 점을 쓴다. 목표각이 60°를 넘으면 `sharp_turn_v` 기본 0.06 m/s로 제한하고 `2.5 × 목표각`으로 회전한다. 그 외에는 pure pursuit에 PID 보정을 더한 뒤 `omega_max`로 제한한다. |
| 이전 계획이 남고 입력이 끊김 | 기존 제어는 시각을 검사하지 않고 남은 odom 점을 프루닝하며 추종한다. 두 점 미만이 되면 같은 탐색 분기로 간다. 해당 탐색에 들어가기 전에도 지나는 점이 적으면 이전 경로가 계속 남을 수 있다. |

추가한 유일한 손실 정책은 입력 만료 정지다. 단일 노드는 성공적으로 재계획한 이미지의 헤더 시각을, 분리 노드는 `LinePath.header.stamp`를 검사한다. 새 입력이 갱신되고 경로 자체가 비어 있으면 원래 탐색 규칙으로 복귀한다. 같은 낡은 기하를 새 시각으로 계속 재발행하는 경우는 입력 중단과 구분된다. [기존 프루닝](../../src/line_follower/line_follower/planning/rule.py) · [제어 분기](../../src/line_follower/line_follower/node_core.py)

## 저장 로그에서 본 주행

인지 로그는 지도 갱신에 사용한 마스크와 자세를 기록한다. 실시간 planner 출력을 담지 않으므로 아래 두 행의 경로점과 명령은 저장 마스크를 Rule planner와 제어기에 다시 넣어 계산했다. 궤적의 이동과 방향 변화는 실제 저장된 world x/y로 계산했다. 뒤 0.20초의 이동 방향 변화는 차체 yaw나 명령 각속도를 뜻하지 않는다.

| `descent_tiles` 로그 | 프레임 / 시각 | 재구성 경로 | 재생 `v,w` [m/s, rad/s] | 저장 궤적 변화 |
|---|---:|---:|---:|---|
| `E1_tile_050` | 456 / 15.467 s | 6점, 9.8 cm | 0.117, −0.457 | 뒤 0.20 s에 1.5 cm 이동. 직전 대비 이동 방향 −5.3°. |
| `E2_tile_030` | 459 / 15.867 s | 5점, 8.9 cm | 0.060, −0.245 | 뒤 0.20 s에 1.2 cm 이동. 직전 대비 이동 방향 −3.5°. |

경로 자체를 저장한 Gazebo `corner34_rmap/06_01` 스냅샷도 확인했다. `snap3`은 20.328 s에 4점·5.6 cm였고 이후 0.20 s 궤적에서 5.85 cm를 움직였다. `snap4`와 `snap5`는 20.636 s와 20.976 s에 각각 1점이었다. 이후 0.20 s 동안 각각 5.46 cm와 4.83 cm를 움직였다. 가장 가까운 이후 텔레메트리 명령은 각각 20.640 s의 `0.250, −0.295`와 21.008 s의 `0.248, −0.270`이었다. 스냅샷과 텔레메트리는 취득 주기가 달라 그 한 점을 50 Hz 제어기가 실제 읽었던 명령 틱과 일대일로 대응시킬 수 없다.

## 재현 및 검증

두 구현의 실수 명령을 IEEE 754 바이트로 비교했다. `corner34_rmap` 19개, `snap_official` 9개, `snap` 36개로 실측 경로·자세 스냅샷 64개를 사용했다. 직전 텔레메트리 명령을 초기값으로 사용한 독립 틱이었다. 인지 순차 재생은 `E1_tile_050` 571틱과 `E2_tile_030` 3,676틱이다. 경로가 두 점 미만인 틱은 각각 12개와 18개, 두 점 이상이면서 경로 길이 ≤10 cm인 틱은 각각 48개와 36개였다. **총 4,311틱 모두 `(v,w)` 비트 일치, 불일치 0틱.** 모든 계산은 CPU에서 낮은 우선순위로 실행했다.

```bash
lead=/home/rvlab/26_robotprogramming_project/experiments/results/lead
python_lf=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
nice -n 19 env OPENBLAS_NUM_THREADS=1 PYTHONPATH=src/line_follower "$python_lf" -u \
  experiments/eval/control_log_replay.py --baseline 2d7f5ce \
  --snapshots "$lead"/{corner34_rmap,snap_official,snap} \
  --perception "$lead"/descent_tiles/{E1_tile_050,E2_tile_030} \
  --params src/line_follower/config/rule.yaml experiments/isaac/params/v9_raw.yaml
nice -n 19 env OPENBLAS_NUM_THREADS=1 PYTHONPATH=src/line_follower "$python_lf" \
  -m pytest -q src/line_follower/test
```

지정 Python으로 패키지 전체 테스트를 실행해 **211개 통과, 실패 0개**였다. anyio의 pytest 플러그인에서 이름 변경 경고 1개가 나왔다. 순차 재생은 로그의 BEV와 기록 자세를 고정하고 원 실행에서 별도 기록되지 않은 지도 갱신 사건은 생략한다. 두 제어 구현에 같은 입력을 비교하는 데 사용했다. ROS DDS 연결, 실제 제어 콜백 지연, 폐루프와 Jetson 주행은 안 돌림.

## 후속 변경 — 명시적 추종 경계와 기준 자세

`LocalPath.msg` 끝에 `has_tracking_metadata`, `trackable_point_count`, `planning_odom_x/y/yaw`를 추가했다. 플래그가 참인 메시지에서 추종점은 `points[:trackable_point_count]`이며 나머지는 판단에서 지정한 외삽 접미부다. Judge는 `last_local`의 전체 점 수에서 `predicted` 수를 빼서 경계를 채운다. 신뢰도 0.2의 MEMORY 관측도 추종 구간 안에 있으면 사용하고, 경계 뒤의 점은 신뢰도와 관계없이 제외한다. `points`, `target_point`, `target_heading`, `mode`, `speed_limit`, 유효기간 등 기존 필드는 종전 값과 의미를 유지한다.

Judge가 odom 점을 `base_link`로 옮기는 데 사용한 `(x,y,yaw)`를 같은 메시지에 싣는다. 단일 및 분리 제어는 이 값으로 점을 odom에 고정하고 각 틱에 최신 자세 기준으로 변환한다. 분리 노드는 현재 제어 자세를 받는 데 여전히 `/lf/pose`를 사용한다. 발행 시점을 추정하던 pose 이력은 양쪽에서 제거했다.

메타데이터가 비어 있거나 유효한 추종점이 2개 미만이면 기하는 기존 경로로 복귀한다. 속도 상한은 앞서 정의한 유효성 규칙에 따라 독립적으로 적용된다. 기존 소비자 소스는 새 필드를 사용하지 않아도 된다. ROS 메시지 타입 정의가 바뀌므로 배포 시 발행·구독 노드가 같은 새 인터페이스로 빌드되어야 한다. 새 파이썬 코드가 예전 생성 메시지 모듈을 불러오면 Judge는 기존 형식으로 발행하고 제어는 기하를 기존 경로로 복귀한다.

판단 코드 변경은 이 브랜치의 `src/line_follower/line_follower/planning/judge.py` 발행부 한 곳이다. 외삽 생성과 속도 산출은 그대로이며 `lead-planning` 워크트리에는 변경을 가하지 않았다. 테스트는 기준 자세의 평행이동과 회전, 낮은 신뢰도의 기억점, 명시적 접미부, 메타데이터가 빠진 메시지, 별도 속도 상한을 다룬다. [인터페이스](../../src/line_follower_interfaces/msg/LocalPath.msg) · [판단 발행부](../../src/line_follower/line_follower/planning/judge.py) · [제어 소비부](../../src/line_follower/line_follower/control/local_path.py)

위 두 재현 명령을 다시 실행했다. pytest는 **218개 통과, 실패 0개**였고 anyio 경고 1개가 나왔다. 두 노드가 공유하는 기본 제어 틱에서 `2d7f5ce` 기준과 저장 경로 64틱, 인지 로그 재구성 4,247틱을 비교해 **4,311틱 모두 비트 일치**했다. ROS 인터페이스 재빌드와 DDS 실행 검증은 안 돌림.
