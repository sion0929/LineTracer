# 평대 감속 제어 옵션

기준 커밋은 `0c1089f`다. 단일 노드와 분리 노드가 공유하는 `RuleController`에 `v_deck`과 `deck_slow_settle_deg`를 추가했다. 기본값은 각각 `0.0 m/s`(꺼짐), `1.0°`다. 분리 노드는 기존 `/lf/pose`로 받은 `slope_state`와 `pitch_f`를 쓰며, 두 파라미터는 공통 선언과 시작 설정 로그에 포함된다.

`slope_state == 'deck'`이고 `abs(pitch_f) < 1.0°`가 처음 성립할 때 감속을 시작한다. 이후 피치가 다시 1.0° 이상이 되어도 평대 상태 동안 상한을 유지한다. 평대를 벗어나면 상한을 해제하고 기존 속도 목표로 가속한다. 오르막 상태에서는 평대 상한이 걸리지 않는다. 감속 상한은 직전 명령에서 한 틱당 최대 `a_dec * dt`만큼 낮아지고, 복귀 선속도는 `a_acc * dt`만큼 올라간다. 동일한 틱 입력과 직전 명령에서 pure pursuit 목표점, PID와 각속도 `w`는 기존 계산을 그대로 사용한다. 이 확인은 고정 입력에서의 제어 계산에 해당한다. 실제 또는 폐루프에서 평지 오분류가 주행 시간과 궤적에 미치는 영향은 측정 전이다.

## 파일럿 설정

| 오버레이 | `v_deck` | `v_max = 0.25 m/s` 대비 | 50 Hz에서 상한 도달 / 복귀 |
|---|---:|---:|---:|
| `experiments/isaac/params/deck_slow60.yaml` | 0.15 m/s | 60% | 17틱 / 9틱 |
| `experiments/isaac/params/deck_slow35.yaml` | 0.09 m/s | 36% | 27틱 / 14틱 |

두 설정 모두 `rule.yaml`의 `v_min = 0.06 m/s`보다 높다. 표의 틱 수는 직선에서 0.25 m/s로 진입하고 `a_dec = 0.3 m/s²`, `a_acc = 0.6 m/s²`를 쓰는 경우다. 곡률, 열린 경로, 종점이나 급회전이 더 낮은 속도를 요구하면 기존 제한이 적용된다. 유효 경로 추종 중 0.06 m/s 미만의 양수 상한도 적용되며, 이때 해제 직후 하한으로 뛰지 않도록 가속을 제한한다. 경로를 잃거나 종점에 도착했을 때는 공유 제어 루프의 탐색·정지 처리가 적용된다.

파일럿은 기존 기본 YAML 뒤에 감속 오버레이 하나를 추가하고 동일 맵·시드·조건의 기준군과 비교한다. 첫 평대 판정, 피치 정착, 감속 시작, 하강 판정의 순서를 기록한다. 오르막 명령 속도, 평대 실제 속도와 횡오차, 평대 통과 시간, 완주 여부를 함께 확인한다.

## 평대에서 잠깐 정지 후 재출발하는 안

평대에서 차체가 수평으로 정착한 뒤 평대당 한 번만 실행한다. 하강 진입까지의 추정 여유 거리가 현재 속도의 제동거리 `v²/(2 a_dec)`와 여유 폭을 합친 값보다 크고 경로가 유효할 때 시작한다. 0.25 m/s와 0.3 m/s²에서 제동거리 추정값은 0.104 m다. 실험 초기 여유 폭은 0.10 m로 두어 추정 여유 거리가 0.204 m를 넘는 경우만 대상으로 삼는다.

`a_dec`로 0까지 감속하고 odom으로 정지를 확인한 시점부터 0.5초 동안 `(v, w) = (0, 0)`을 유지한다. 카메라로 지도와 경로를 계속 갱신한 다음 `a_acc`로 재출발한다. 평대 상태를 벗어나거나 경로를 잃으면 정지 시퀀스를 취소하고 기존 제어·복구로 복귀한다. 재출발 후에는 같은 평대에서 다시 정지하지 않는다. 이 변형은 설계만 했다.

## CPU 검증

```bash
env PYTHONPATH=src/line_follower OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  nice -n 19 /home/rvlab/miniforge3/envs/lf_b_dl/bin/python -m pytest -q src/line_follower/test

env PYTHONPATH=src/line_follower OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  nice -n 19 /home/rvlab/miniforge3/envs/lf_b_dl/bin/python \
  experiments/eval/control_step_replay.py --baseline 0c1089f \
  --params experiments/isaac/params/v10_hill_pathmap.yaml \
  /home/rvlab/26_robotprogramming_project/experiments/results/lead/v10_video/tile_{014,029}/perception_log
```

- pytest **199개 통과**, anyio 폐기 예정 API 경고 1개. 옵션 적용 전 새 테스트에서 감속 관련 4개가 실패했고, 옵션 적용 후 모두 통과했다.
- 재생 제어 입력은 기존 V10 로그의 odom 자세·이동거리, 필터링된 피치, 경사 상태와 BEV 관측을 사용했다. 원본 주행의 경로는 로그에 없어서 동일한 BEV와 자세로 공통 경로를 복원했다. 한 카메라 프레임당 제어 틱을 한 번 실행하고 각 제어기의 직전 명령을 다음 틱에 피드백했다. 기준 제어기는 Git에서 읽은 `0c1089f` 버전이다.
- `v_deck=0.0`에서 `tile_014` 1,698틱, `tile_029` 1,784틱의 `(v, w)`를 두 개의 64비트 부동소수점 바이트로 비교했다. 총 **3,482/3,482틱 일치**. 유효 경로 추종은 3,457틱이었고, 경사 상태별 전체 틱은 평지 3,144, 오르막 126, 평대 84, 내리막 128이다.
- 새 Isaac·Gazebo 폐루프, ROS 분리 실행, Jetson 실물은 안 돌림.
