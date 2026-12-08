# 2026-12-09 실차 테스트 묶음 (총괄)

이 브랜치들은 **테스트 기록용**이다. main에 합치지 않는다. 제어(속도)·판단 최적화를 실차 테스트로 데이터만 쌓는 중이다.
모두 젯슨 로컬에만 있던 것을 다른 노트북에서 볼 수 있게 올렸다. bag은 외장하드에 있고 올리지 않았다(R10).

## 브랜치

| GitHub 브랜치 | 내용 | 젯슨의 같은 코드 |
|---|---|---|
| `test/p6-field-20261209` | P6 코드 + 출발 대기 draft(`wait_go`, `go.sh`) + 제어 코너 overlay 3개와 평가 도구 + 실행 스크립트·실행 기록(이 폴더) | `~/lf_run_1205/p6` (설치본), 제어 worktree의 untracked 파일 |
| `test/p6-plan2-20261209` | P6 + 출발 대기 draft + 판단 사각지대 연결 v2 패치(`judge.py`, `LINK_STUB_BLIND`) | `~/lf_run_1205/p6_plan2` |
| `test/lead-enter-go-20261209` | 총괄: 엔터로 바로 출발(노드를 미리 띄우고 0으로 붙잡음). 단위 테스트만 통과, 종단 시험 안 끝남, 실차 안 씀 | 총괄-사본 worktree |

- P6 = `p6/shake-skip` `0595230a` (V20 `19f6f7f8` 위 42커밋: p5_pp7 + 1208 보정 + 블랙햇 튜닝 + 흔들림 지도 건너뛰기 + 속도 0.26).
- 출발 대기 draft와 `overlay_corner_alat010.yaml`은 젯슨 `~/lf_run_1205/p6`에 커밋 안 된 채 있던 것을 그대로 옮겼다(커밋 `16f6708c`).
- 제어 overlay와 `experiments/control/corner/`는 제어 세션 작업(2026-12-09 01:30–01:38)을 올린 시점 그대로 복사했다. 제어 worktree에서는 아직 커밋 안 된 상태다.

## 오늘 녹화 (자세히는 `logs/runs_20261209.md`)

| bag (외장하드) | 설정 |
|---|---|
| p5_pp7_12 | P6 + a_lat 0.10 (제어 1단계 값) |
| p5_pp7_13, p5_pp7_15 | 제어 1단계 (`overlay_corner_fast_1_alat010.yaml`) |
| p5_pp7_14 | 판단 2단계 (`test/p6-plan2-20261209`, 코너 overlay 없음) |
| p5_pp7_16 | 제어 2단계 (`overlay_corner_fast_2_alat012_seg.yaml`) |

이름이 p5_pp7인 것은 `~/bag.sh` 기본값 때문이다. 기준 주행은 2026-12-08 P6_04(a_lat 0.05).

## 실행 스크립트 (`tools/`, 젯슨 경로 그대로)

- `run_ctrl.sh [1|2|pivot]`: P6 + 제어 overlay. `run_plan2.sh`: 판단 2단계. 둘 다 `wait_go`라서 `준비완료 READY` 뒤 `go.sh`로 출발, `stop.sh`로 정지.
- `kill_orphans.sh`: 출발 대기 draft는 Ctrl+C로 끌 때 planning/control 노드를 고아로 남긴다(남은 control이 `/cmd_vel`을 계속 보냄). `run_ctrl.sh`, `run_plan2.sh`는 시작·종료 때 이것을 부른다. `run_p6.sh`는 부르지 않는다.
- 출발 대기 draft는 GO 뒤에 planning/control을 새로 띄워서 GO → 출발이 약 5–6초 걸린다(로그: GO 후 노드 기동 2.0–2.4초).

## 다른 노트북에서

```bash
git fetch origin
git checkout test/p6-field-20261209        # 또는 test/p6-plan2-20261209
colcon build --packages-select line_follower_interfaces line_follower && source install/setup.bash
```

CI 5단계(R9)는 돌리지 않았다. PR을 만들 때 돌린다.
