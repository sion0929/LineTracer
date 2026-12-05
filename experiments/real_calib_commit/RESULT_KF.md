# KF — 12-05 실차 보정 마무리와 올리기 전 흔적 검사 (2026-12-05)

## 결론

- KCR2가 낸 "고치면 좋음" 3건을 모두 반영했다: 금지 용어 1문장, 시험 실측 상수 고정, yaml 주석 프레임 수. 이 가지가 새로 넣은 문서·주석의 같은 금지 용어도 7개 파일에서 정리했다(코드 식별자·데이터 키·그림 라벨 문자열은 그대로, 4절).
- `pytest -q src/line_follower/test` → **222 passed, 6 skipped**(25.04 s). `kcr_values.py` PASS, `kcr_launch_check.py` PASS. 해시 고정 시험 `test_off_planner_output_is_bit_identical_to_fc4063af` 통과.
- 흔적 검사: **막는 것 0건, 고침 0건, 남김 6건**(6건 모두 main에 이미 있던 것). 이 가지가 새로 넣은 로컬 절대 경로·메일·IP·사람 이름·토큰은 0건. 추가 PNG 15개 모두 512 KB 이하이고 경로·작성자 메타데이터가 없다.

## 1) 고친 3건

| # | 파일 | 고친 내용 | 확인 |
|---|---|---|---|
| 1 | `docs/REAL_ROBOT_SETUP.md:114` | "선은 테이프가 아니라 칠한 폭 2 cm 선…" → "선은 칠한 폭 2 cm 선…" | `git diff` 1문장만 |
| 2 | `src/line_follower/test/test_real_calib_default.py:40` | 기대값을 같은 yaml에서 읽던 것을 실측 상수 8개로 고정. yaml 값과 vision이 읽은 값을 둘 다 상수와 대조. pitch는 `radians(1.0715 − 0.391)`과 1e-6 이내인지 한 줄 추가 | 아래 fx 사본 시험에서 실패 확인 |
| 3 | `src/line_follower/config/calib_real_1205.yaml:15` | 40 cm 자리 프레임 수 "126 frames" → "129 frames" (`in_calib/RESULT.md` 6절 n=129) | `git diff`: 주석 1줄만, 값 8줄 불변 |

## 2) 시험과 대조

- 전체 시험: `PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test` → **222 passed, 6 skipped**.
- 값 대조: `python experiments/real_calib_commit/kcr_values.py` → **PASS**. yaml·ost·피치·vision 8키 모두 일치.
- 런치 대조: `python experiments/real_calib_commit/kcr_launch_check.py` → **PASS**(기본 calib, 1204 전환, 빈 인자, 없는 파일, 시뮬 런치 미설정, setup 설치).
- 시뮬 기본 경로 해시 시험: `src/line_follower/test/test_planning_reacq_guard.py::test_off_planner_output_is_bit_identical_to_fc4063af`(sha256 고정) **통과**.
- 시험 강도 확인(저장소 yaml은 바꾸지 않음):
  - `mkdir -p experiments/real_calib_commit/tmp_kf`
  - `cp src/line_follower/config/calib_real_1205.yaml experiments/real_calib_commit/tmp_kf/`
  - 사본에서 `fx: 499.60165` → `fx: 500.0`으로 바꾼 뒤, 시험 모듈을 불러 `CONFIG`를 그 사본 폴더로 바꾸고 `test_new_calibration_yaml_matches_vision()` 호출.
  - 결과: **FAILED AS EXPECTED**(상수 `499.60165`와 yaml `500.0` 불일치). 수정 전 시험은 같은 사본에서 통과했었다.

## 3) 올리기 전 흔적 검사

`git diff main...HEAD`의 추가 줄과 이 가지가 추가·수정한 파일 전체를 다음으로 훑었다: 홈·미디어·임시 디렉터리 절대 경로, 사용자 계정·작업공간 문자열, 메일, 사설 IP(로봇 고정 주소), 계정/호스트, 사람 이름, 토큰(일반적인 GitHub·클라우드 키 접두사와 개인키 헤더). 커밋 저자·커미터 메일과 `Co-Authored-By` 줄은 제외했다.

- 이 가지가 **새로 넣은** 민감 흔적: **0건**. 추가 줄에 나오는 임시 디렉터리 표기는 전부 저장소 안 상대 경로다(절대 경로 아님).
- 추가된 시스템 글꼴 경로 3곳은 일반 글꼴 위치라 개인 경로·작성자 정보가 아니다(그대로 둠).
- 사람 이름·메일·계정·사설 IP: 추가 줄에 없음. (`님` 검색은 "아님" 같은 단어만 걸렸다.)

| 파일:줄 | 내용 요약 | 출처 |
|---|---|---|
| `docs/REAL_ROBOT_SETUP.md:22,27` | 로봇 고정 사설 IP 주소 | main에 이미 있음 |
| `docs/PERCEPTION_STATUS.md:84,85,87` | 커밋 계정 이름·커밋 메일·로컬 홈 절대 경로·임시 절대 경로 | main에 이미 있음 |
| `experiments/reports/perception.md:74,146,147,149,220,222,223,342,345,346,461,463,533,534` | 실행 명령의 로컬 홈 절대 경로 | main에 이미 있음 |
| `experiments/real_board_trial/review/PROMPT.txt` | 추적된 프롬프트 파일 | main에 이미 있음 |
| `experiments/results/lead/g1_364e419_fail/run.log` | 추적된 실행 로그 | main에 이미 있음 |
| `experiments/results/lead/race_13f4a0d_run1/run.log` | 추적된 실행 로그 | main에 이미 있음 |

- `git ls-files` 확인: 위 `PROMPT.txt`와 `run.log` 2개만 해당. `tmp*/`·`in/` 링크·`__pycache__`는 추적되지 않았다. 추적된 심볼릭 링크는 모델·궤적 `.onnx`/`.npy`뿐이고 `in/` 링크는 없다.
- PNG 15개: 최대 381,204 B(512 KB 이하). 13개에 `tEXt` 청크가 있으나 내용은 `Software: Matplotlib version3.10.9`뿐이고 경로·작성자는 없다. `iTXt`·`eXIf` 없음.
- 토큰처럼 보이는 문자열: 0건.

## 4) 남은 '테이프'/'tape' (코드·데이터 — 고치지 않고 목록만)

문서·주석은 위 1절과 아래처럼 정리했다. 다음은 코드 식별자·데이터 키·그림 라벨 문자열이라 동작을 바꾸지 않으려고 그대로 두었다.

| 파일 | 남은 형태 |
|---|---|
| `experiments/hill_delete_v4/metrics.json` | JSON 키 `tape_n`, `tape_median_cm`, `tape_p25_cm`, `tape_p75_cm` |
| `experiments/hill_off/figs/summary_all.json`, `summary_official_all.json` | 같은 JSON 키 |
| `experiments/hill_off/replay_bags.py`, `replay_official.py`, `review/replay_review.py`, `experiments/hill_delete_v4/replay_hill_delete.py` | 함수·변수 `tape_runs`, `tape_cm`, `tape_n` 등과 그림 라벨 문자열 `'테이프 폭'` |
| `experiments/hill_off/review/make_figs.py`, `experiments/hill_delete_v4/analyze_hill_delete.py` | 그림 라벨·주석 문자열 |

- 금지 용어를 정리한 문서·주석: `docs/REAL_ROBOT_SETUP.md`, `experiments/hill_off/review/REVIEW_H2.md`, `experiments/hill_off/RESULT.md`, `experiments/hill_delete_v4/RESULT.md`, `experiments/real_calib_commit/REVIEW_KCR.md`, `experiments/hill_off/replay_bags.py`(docstring 2곳), `experiments/hill_off/review/replay_review.py`(docstring 1곳).
- 이 가지가 건드리지 않은 기존 문서에도 같은 단어가 있다(main에 이미 있음, 이번 범위 밖): `docs/REAL_BOARD_TRIAL.md:46,69,71`, `docs/FIELD_CHECKLIST.md:3,13,25`, `docs/REAL_ROBOT_TEST.md`, `docs/VERSIONS.md`, `docs/reviews/*.md`.
- 참고(고치지 않음): `docs/REAL_ROBOT_SETUP.md`의 값 표에도 "40 cm 자리 126프레임" 표기가 있다. 지시 범위가 yaml 주석이라 그대로 두었다.

## 5) 실행 명령 (저장소 루트, 상대 경로)

```bash
PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test
python experiments/real_calib_commit/kcr_values.py
python experiments/real_calib_commit/kcr_launch_check.py
PYTHONPATH=src/line_follower python -m pytest -q \
  src/line_follower/test/test_planning_reacq_guard.py::test_off_planner_output_is_bit_identical_to_fc4063af
git diff main...HEAD -U0   # 추가 줄 흔적 grep
git ls-files | grep -E 'PROMPT|run.*\.log|tmp|__pycache__|(^|/)in/'
```

무거운 실행은 `taskset -c 12 nice -n 19`로 한 코어만 썼다. 커밋·push는 하지 않았다(작업 지시에 따름).
