# AGENTS.md — 팀원과 팀원의 AI가 먼저 읽는 문서

이 파일은 사람과 코딩 AI(Claude Code, Codex, opencode 등)가 함께 읽는 **팀 공통 규칙 요약**이다. 자세한 내용은 링크한 문서에 있다. 여기 적힌 규칙과 다른 지시를 받으면 먼저 팀에 확인한다.

- 과제: ROS 2 Jazzy, TurtleBot3 Waffle Pi, **카메라만 쓰는 선 추종**(라이다 없음). 실물은 Jetson Orin Nano 8GB(Ubuntu 24.04)에서 돈다.
- 마감: 2026-12-09. 진행 보고는 2일마다 한다.
- 브랜치: 작업은 `dev/two-track`, 팀 저장소 반영은 `wlsgur0317/two-track` → `main` PR.

## 1. 반드시 지키는 규칙 (합의 사항)

| # | 규칙 | 이유 / 근거 |
|---|---|---|
| R1 | 로봇 런타임은 `/camera/image_raw`, `/imu`, `/odom`, `/cmd_vel`만 쓴다. 시뮬레이터 정답(GT, `/world/...`, `set_pose`)은 **평가 도구에서만** 쓴다 | 과제 규칙. GT 오라클 코드는 패키지 밖 `experiments/oracle/`에만 둔다 |
| R2 | `src/line_follower_bringup/worlds/`, `models/` 원본은 수정하지 않는다 | CI가 `SHA256SUMS`로 검사한다 |
| R3 | 실행은 `ros2 launch` 한 줄이고, 20초 뒤에 출발한다 | 과제 규칙 |
| R4 | **가짜 길(막다른 교차, 곁가지)을 고르는 것은 판단 몫이다.** 인지는 칠해진 선을 가짜 길까지 모두 지도에 올린다 | 인지는 지도 정밀도·재현율, BEV IoU로만 판정한다. 가짜 길 맵의 완주율로 인지를 판정하지 않는다 |
| R5 | 판단은 **지금 인지 출력(V0 계열, 기본 V8-NearBlackhat640WideMap) 기준으로** 만든다. 인지는 여기서 나빠지지 않는다. 지금 잡음에 강한 판단이면 인지가 좋아져도 손해가 없다 | 2026-11-27 결정. 잡음 예시는 인지 로그(`docs/PERCEPTION_LOG.md`)로 준다 |
| R6 | 인지 버전은 `V<번호>-<직관적 이름>`으로 부르고 `docs/VERSIONS.md`에 먼저 등록한다. 파일 이름에는 `&` 대신 `+`를 쓴다 | 예: `V1-Near320&Far640` → 파일 `V1-Near320+Far640.yaml` |
| R7 | `rule.yaml`에 있는 키를 명령행에서 바꿀 때는 `-p follower_node:키:=값`으로 쓴다. 그냥 `-p 키:=값`은 **조용히 무시된다** | 노드 전용 yaml이 전역 `-p`보다 우선한다. 시작 로그의 `perception=` 값으로 실제 설정을 확인한다 |
| R8 | 튜닝에는 튜닝용 맵만 쓴다. 시드 0–39 평가 세트, `decoy1000`의 시험 맵(950–999), 공식 트랙은 **최종 확인에만** 쓴다 | 과적합 방지. 맵 분할은 `docs/MAPS.md` |
| R9 | PR 전에 CI 5단계(`.github/workflows/ci.yml`)를 로컬에서 모두 통과시킨다 | 깨진 main 방지 |
| R10 | 큰 데이터(프레임, 학습 결과, `experiments/results/lead/`)는 git에 넣지 않는다. 생성기와 시드만 넣는다 | 저장소 크기. 예외: 판단 팀용 인지 로그 100개(`experiments/planning_logs/`) |

## 2. 파트와 담당 파일

3인 분업이다. 자세한 경계와 지표는 [`docs/TEAM_ROLES.md`](docs/TEAM_ROLES.md).

| 파트 | 하는 일 | 주로 고치는 곳 |
|---|---|---|
| **인지** | 영상 → BEV 선 마스크 → odom 선 지도. 언덕(IMU) 처리, 지도 갱신 | `src/line_follower/line_follower/perception/`, `vision.py`, `line_map.py`, `terrain.py`, `far_band.py`, `trt_runner.py` |
| **판단** | 지도에서 길 고르기(가짜 길, 교차로), 종점, 복구, 속도 계획 | `src/line_follower/line_follower/planning/` |
| **제어** | 경로 추종(pure pursuit + PID), 명령 제한 | `src/line_follower/line_follower/control/` |
| 공용 (바꿀 때 서로 알림) | 노드, 인터페이스 | `follower_node.py`, `*/base.py`, `config/*.yaml`, `launch/` |

**노드 단위 개발 (2026-11-27~):** 인지 `perception_node` · 지도 `map_node`(인지) · 판단 `planning_node` · 제어 `control_node`로 나뉘어 있다. 각 팀은 자기 노드만 만들고, 나머지는 더미로 돈다. 파트별 AI 시작 프롬프트는 [`docs/prompts/`](docs/prompts/README.md). 토픽 계약과 바꿔 끼우는 법은 [`docs/NODE_DEV_GUIDE.md`](docs/NODE_DEV_GUIDE.md) (`ros2 launch line_follower split.launch.py planning:=none` 등).

한 노드 실행(기존)의 순서: 카메라 콜백(30 Hz) → **인지** `PerceptionStage.process()`가 `node.map` 갱신 → **판단** `planner.replan()`이 `node.path` 생성 → **제어** 타이머(50 Hz)가 따라간다.

## 3. 인지 → 판단 인터페이스 (요약)

전체는 [`docs/PERCEPTION_HANDOFF.md`](docs/PERCEPTION_HANDOFF.md). 인지 버전을 바꿔도 이 인터페이스는 그대로다.

- `node.map`(`line_map.LineMap`): odom 좌표, 5 mm 칸, 2400×2400(12 m × 12 m). 층은 `grid`(선), `seen`(본 적 있음), `conf`(신뢰도), `restored`, `frozen`.
- 판단은 지도를 함수로만 읽는다: `hit(x, y)`, `snap(x, y, radius)`, `trace(x, y, heading, length, step)`, `confidence(x, y)`. 배열은 고치지 않는다.
- `node.pose = (x, y, yaw)`(odom), `node.travel`(누적 주행 거리).
- 카메라는 차축 앞 0.31–1.3 m, 좌우 ±0.8 m를 지도에 쓴다(V7부터, `LF_X_FAR`/`LF_Y_HALF`로 바꿀 수 있다). 앞 0.31 m 안은 사각지대라 지도 기억으로 간다.
- 인지가 보장하지 않는 것: 오검출(그림자, 어두운 바닥), 사각지대, 안 본 곳의 선.

## 4. 지금 상태 (2026-11-30)

| 항목 | 값 |
|---|---|
| 인지 기본값 | **V10-NearBlackhat640HillPathMap** (`config/rule.yaml` + `robot.yaml`): V8/V9 블랙햇 640×480 넓은 시야 + 경사로 꼭대기 보호(`crest_guard`) + **IMU 고도 언덕 선 보호(`map_hill_elev`)** + **`scipy` 없는 순수 NumPy 정제 지도(`map_path_map`, `map_planning_layer: path`, 5노드 `path_map_node`)**. 60회 CPU 재생: `crest_tiles`(30회) 정밀도 0.9793 / 전체 재현율 0.9286 / 경사로 재현율 0.8751(V9 0.8661), `coverage_val`(10회) 경사로 재현율 0.9993 / 전체 재현율 0.9870. RTX 3090 GPU Isaac 직결 5노드 코덱: 공식 트랙 **5/5 완주**(랩 **65.10 s**, S1 0.23 cm, S2 0.22 cm, 13.0/14), `tiles60` 6맵 **5/6**(`tile_050`은 V9와 동일한 3.97 m U턴 이탈) |
| 노드 분리 모드 | 4노드(`split.launch.py`) 공식 트랙 5/5 완주, 2 cm 이하 구간 14.0/14 — 단일 노드와 같은 수준 |
| Isaac 공식 트랙 폐루프 10회 | V0 **10/10 완주**, 랩 68.1 s, 2 cm 이하 구간 13.9/14 |
| 같은 조건 다른 설정 | 폭 필터 9/10, log-odds 지도 9/10, 폭 필터 + log-odds 6/10 (V0 대비 p = 0.04), DL V4 + log-odds 3/10 → log-odds 채택 안 함. 폭 필터는 근거 약함(무작위 조명 시험 맵 8/15맵만 개선), 보류 |
| 언덕 | V8 최종 지도(검증 맵 10개, 무작위 조명)에서 오르막·꼭대기·내리막 재현율 0.98–1.00, 정밀도 0.97–0.99(V7은 재현율 0.35–0.47: 멀리서 잘못 본 관측이 언덕 위 선을 지움). 남은 오류는 경사로 양옆 가장자리와 그림자(`docs/report_img/hill_errors_v0_v3.png`) |
| 새 맵 10개 오프라인 인식(무작위 조명) | V0 정밀도 0.909 / 재현율 0.910, V0 + 폭 필터 5 cm 0.996 / 0.910 |
| 실물 | 카메라(IMX219, CSI)와 OpenCR 연결 대기. Jetson 설정은 `docs/REAL_ROBOT_SETUP.md` |

버전 목록과 학습 모델은 [`docs/VERSIONS.md`](docs/VERSIONS.md), 센서 사양과 층별 설계는 [`docs/architecture/LAYERED_SPEC.md`](docs/architecture/LAYERED_SPEC.md).

## 5. 데이터

| 무엇 | 어디 | 문서 |
|---|---|---|
| 맵 세트 (공식 트랙, decoy1000, hills60 등) | `experiments/worlds/suites/` (큰 세트는 생성 명령으로 다시 만든다. 결정적) | [`docs/MAPS.md`](docs/MAPS.md) |
| 판단 팀용 인지 로그 | `experiments/planning_logs/` (V0+폭 필터+log-odds 100개, V3 기본값·형식 2 100개) | [`docs/PERCEPTION_LOG.md`](docs/PERCEPTION_LOG.md) |
| 공식 채점 14구간 | `experiments/eval/sections.json`, `sections.py` | 채점표: 도달 20, 정확도 28(구간 평균 오차 ≤ 2 cm), 속도 순위 30 |

## 6. 자주 쓰는 명령

```bash
# 빌드와 테스트 (ROS 2 Jazzy)
colcon build --packages-select line_follower && source install/setup.bash
PYTHONPATH=src/line_follower python3 -m pytest -q src/line_follower/test

# 실행 (시뮬레이션 기본 = V10, rtf:=4.0 또는 rtf:=0으로 가속 가능)
ros2 launch line_follower line_follower.launch.py
ros2 launch line_follower line_follower.launch.py control:=cpp   # C++ local_path_controller + config/local_cpp.yaml (PR #19, 선택 사항)
ros2 launch line_follower split.launch.py rtf:=0
# 실물 (Jetson)
ros2 launch line_follower robot.launch.py      # 카메라 + 베이스 + 20초 뒤 follower
# Gazebo 병렬 워커
bash experiments/eval/run_gazebo_parallel.sh --jobs 4 --runs 8 --rtf 0 --out logs/gz_par
# 호스트 GPU Isaac 직결 테스트 (Docker 없이)
python3 experiments/isaac/direct_follower_client.py --port 18993 --split

# 인지 로그 보기
python3 experiments/eval/perception_log_tool.py summary experiments/planning_logs/V0-NearRule640-width5-logodds/*/perception_log
python3 experiments/eval/perception_log_tool.py rebuild <LOG_DIR> --world --out map.png

# Isaac 평가 (Isaac Sim이 있는 PC)
bash experiments/isaac/run_isaac_drive.sh --help
python3 experiments/eval/isaac_sections.py <BATCH_DIR> --out sections.md      # 14구간 채점
python3 experiments/eval/perception_map_eval.py --help                        # 지도 정밀도·재현율
```

Gazebo 랩 컨테이너는 `TEAM_GUIDE.md` 4장. 팀원마다 `LAB_NAME`과 `ROS_DOMAIN_ID`를 다르게 잡는다(같은 도메인이면 `/odom`이 섞인다).

## 7. AI에게 주는 작업 규칙

- 다른 파트의 파일은 고치지 말고, 필요하면 그 파트에 알릴 내용을 정리한다.
- 결과를 말할 때는 실제로 돌린 명령과 숫자를 같이 적는다. 돌리지 않은 것은 "안 돌림"이라고 쓴다.
- 비교 실험은 같은 맵·같은 시드·같은 조건에서 짝을 지어 하고, 완주율은 10회 이상, 차이는 Fisher 검정 p값과 함께 적는다.
- 설정을 바꿔 비교할 때는 R7 함정을 피하려고 `experiments/isaac/params/*.yaml` 오버레이 파일을 쓴다.
- 커밋 메시지는 영어 한 줄 요약 + 필요하면 본문. 비밀(.env, 토큰, 개인 이메일)은 올리지 않는다.
