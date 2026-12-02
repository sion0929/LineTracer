# 현장 점검의 오도메트리 근거

실물의 `turtlebot3_node`는 OpenCR에서 바퀴 엔코더를 읽어 `/odom`을 발행한다. `PoseEstimator.on_odom`은 연속 `/odom` XY의 유클리드 이동량에 전후진 부호를 붙이고, 슬립 조건을 만족할 때 이동량을 줄인 뒤 `travel += abs(ds)`를 실행한다. IMU 방위는 자세 적분에 쓰인다. 제어의 경로 가지치기는 경로 배열을 다루므로 `travel` 계산 밖에 있다. 직진 스크립트는 동일한 `PoseEstimator`와 `robot.yaml`로 구간 전후의 `travel` 차이를 읽는다. [node_core.py](../../src/line_follower/line_follower/node_core.py)

## Isaac 보관 공식 트랙

경로는 호스트의 `experiments/results/lead/` 기준이다. 각 주행의 `trajectory.npy`와 `perception_log/chunk_*.npz`를 시각으로 정렬했다. XY 호장은 `sum(hypot(diff(x), diff(y)))`로, 누적 거리는 마지막 `travel`에서 첫 값을 빼서 계산했다. 중심선 진행은 `trajectory.npy` 네 번째 열의 끝값에서 첫 값을 뺀 것이다. [파일 형식](../eval/isaac_sections.py)

| 보관 경로 | 표본 | XY 호장 | 누적 travel | 중심선 투영 진행 | XY 단축률 |
|---|---:|---:|---:|---:|---:|
| `v10_video/official` | 1,962 | 14.94666 m | 14.94666 m | 15.58512 m | 4.10% |
| `v10_video_deck/official` | 1,958 | 14.93764 m | 14.93764 m | 15.58263 m | 4.14% |

첫 주행에서 중심선 진행 2.008 m까지 XY도 2.008 m였고, 마지막에 0.638 m 차이가 났다. `experiments/gt.npy`의 중심선에서 투영점 앞뒤 0.15 m의 방향 변화가 10°를 넘는 표본은 618개였다. 이 표본에서 중심선 진행 증가량 합과 XY 이동량 합의 차이는 +0.690 m, 나머지에서는 −0.051 m였다. 투영점에서의 중심선 접선과 로봇의 상대 위치로 판정하면 이 표본 중 528개가 회전 안쪽에 있었다. 부호를 붙인 횡변위 중앙값은 안쪽으로 1.82 cm였다. 이 주행의 거리 차이는 코너 안쪽 주행과 중심선 투영이 설명한다. 무잡음 Isaac 직결은 로봇 XY를 오도메트리에도 전달한다. 이 비교는 실물의 엔코더·슬립 배율을 검증하지 않는다. [Isaac 평가 및 센서 생성 코드](../isaac/drive_core.py)

## 시작 로그 변경 검증

`v10_video/official`의 기록된 자세·거리·지도 마스크를 변경 전 `f85f6e1a`와 변경 후의 별도 호스트에 같은 순서로 넣었다. CPU에서 `RulePlanner.replan()` → `ControlLoop.control()`을 실행해 1,962/1,962틱의 경로 좌표, 끝 상태, T 좌표, 복원 횟수와 직렬화한 `(v,w)`가 일치했다. 두 호스트 모두 누적 14.17 m에서 T를 래치했고 91틱 동안 래치 상태였다. 시작 설정 한 줄에만 `finish_min_dist=14.0`이 추가됐다. OpenCV 4.10에서 `PYTHONPATH=src/line_follower PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q src/line_follower/test`는 243 통과, 1 건너뜀이다.

합성 ROS 메시지에서 카메라 15/15프레임의 띠를 찾았고 입력 +1.00°에 대해 +0.990°를 제안했다. 2.000 m를 기준으로 1.980 m 오도메트리를 발행한 검사에서는 배율 0.99000, 슬립 보정 0회를 출력했다. 실물 Jetson·OpenCR 주행은 안 돌렸다.

후속 T 후보 로그는 같은 보관 로그에서 `d36a1a1e`의 `RulePlanner`와 비교했다. 기준값 14.0 m와 분기 검증용 14.5 m에서 각각 1,962틱의 계획 출력과 `(v,w)`가 비트 단위로 일치했다. 14.5 m에서 래치 전 T 표시는 37틱 유지됐고 무시 로그는 14.17 m에서 한 번 나왔다. 5초 간격은 `pytest -q src/line_follower/test/test_rule_planner.py -k early_finish`의 단위 케이스로 검사했다. 후속 변경의 패키지 전체 pytest는 244 통과, 1 건너뜀이다.
