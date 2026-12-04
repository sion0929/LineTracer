# R2 검토 — 실차 시험용 노이즈 필터 PR

대상 `experiments/real_board_trial/review/diff.patch` (origin/main `e8e51267`..HEAD `916fe34e`, src·docs 10파일).
검토 방법: 패치가 `git diff origin/main..HEAD -- src docs`와 동일함을 확인(`diff` 일치), 해당 소스를 직접 읽어 확인. `python3 -m py_compile` 통과. 이 환경에는 pytest/cv2가 없어 테스트는 돌리지 않았습니다.

| # | 파일:줄 | 내용 | 심각도 |
|---|---|---|---|
| 1 | `src/line_follower/line_follower/perception/stage.py:143-161,201-202` · `node_core.py:180-186` · `launch/robot.launch.py:51-61,116-123` | 기본값에서 동작 변화 없음. `rule.comp_filter`/`rule.board_mask`는 `False`, `perf_log_every`는 `0`이라 `process()`가 곧바로 `_process()`로 위임하고 타이밍 코드는 실행되지 않음. `rule.board_margin_cm`/`rule.board_min_inside`는 필터가 꺼져 있어 미사용. bgr undistort 조건은 `or board_on`만 추가되며 `board_on=False`(기본)이므로 기존과 같음. `camera_calib`/`x_near` 기본 `''`는 환경변수를 건드리지 않음 | 이상 없음 |
| 2 | `planning/`·`control/`·`config/competition.yaml` (변경 없음) | `git diff origin/main..HEAD --name-only`에 planning/control/competition.yaml이 없음. node_core 변경은 파라미터 선언과 `SETTING_KEYS` 추가뿐이며 속도/제어 로직 변경 없음 | 이상 없음 |
| 3 | `src/line_follower/line_follower/perception/board.py:15-86` · `perception/rule.py:42-47` | 판은 매 프레임 화면의 HSV 나무색으로 찾고(`board_keep`), 필터는 연결요소 길이/두께/판 위 비율만 봄. 대회 맵의 선 위치·판 크기·출구 위치를 상수나 표로 쓰는 코드 없음 | 이상 없음 |
| 4 | `config/real_board_a.yaml:8-19` · `config/real_board_a_x08.yaml:5` · `node_core.py:120,180-186` | 키 이름과 타입 일치: `rule.comp_filter`/`rule.board_mask`=bool, `rule.board_margin_cm`/`rule.board_min_inside`/`x_far_flat`=float(double), `rule.thin_open`/`perf_log_every`=int, `perception`/`rule.method`=str. YAML 파싱 타입도 확인(`2.5`/`0.25`/`1.0`/`0.8` float, `3`/`30` int, `true` bool) → `InvalidParameterTypeException` 없음 | 이상 없음 |
| 5 | `docs/REAL_BOARD_TRIAL.md:21-38,75-82` | launch 인자(`camera_calib`, `x_near`, `extra_params`)와 파일명(`calib_real_1204.yaml`, `real_board_a.yaml`, `real_board_a_x08.yaml`, `competition.yaml`, `replay_bags.py`)이 실제 launch/파일과 일치. `replay_bags.py`의 `--label/--preset/--out` 인자도 일치. `/home/...` 같은 로컬 경로나 메일 주소 없음 | 이상 없음 |

push 가능
