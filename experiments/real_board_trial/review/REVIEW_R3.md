# R3 검토 — ROI 자르기, 필터 벡터화, lite(board_every), judge:fork_deadend

대상 `experiments/real_board_trial/review/diff_r3.patch`(6b644e9e 기준, `git diff e09e4a8f..6b644e9e -- src docs`).
검토 중 HEAD가 5779732e(`[P] Recompute the cached board area when the ROI box moves`)로 진행되어, 패치와 현재 HEAD를 함께 확인했습니다. 두 차이는 `perception/rule.py`의 `board_box` 캐시 수정 2줄뿐입니다.
방법: 해당 소스 직접 확인, `python3 -m py_compile` 통과, YAML 파싱·타입 확인. 이 환경에는 numpy/cv2가 없어 pytest는 돌리지 않았고, 마스크 수치는 커밋된 `compare_masks.json`을 근거로 했습니다.

| # | 파일:줄 | 내용 | 심각도 |
|---|---|---|---|
| 1 | `perception/rule.py:40-59` · `perception/board.py:93-101` | 기본값(`rule.roi_crop=False`, `rule.board_every=1`)에서는 `box=None`, `every=1`로 기존 경로 그대로다. ROI를 켜면 `valid`의 bbox + 16칸을 자르고 필터 뒤 `full_line[box]=line`으로 되붙인다. `line_mask`/`blackhat_bev`가 `& seen`이라 선 세포는 항상 `valid` 안에 있고, 16칸 여유는 `medianBlur(11)` 반경 5, board margin dilation 반경 5, `thin_open=3` 반경 1보다 크므로 경계 영향이 없다. `compare_masks.json`의 A(ROI 켬) vs A(ROI 끔)는 3102/3102프레임 동일, IoU 1.000 | 이상 없음 |
| 2 | `perception/rule.py:66-78` | `board_every`는 기본 1이라 매 프레임 재계산. 첫 프레임은 `keep is None`으로 재계산하고, ROI/마스크 크기가 바뀌면 `keep.shape != line.shape`로 재계산한다. 첫 프레임·크기 변경은 안전 | 이상 없음 |
| 3 | `perception/rule.py:70-71` (패치) / `rule.py:70-71,77` (HEAD 5779732e) | 패치 스냅샷은 크기만 비교해서, ROI 상자 원점이 같은 크기로 이동하면(피치/IMU 변화) 이전 위치의 `keep`을 새 위치에 적용할 위험이 있다. 현재 HEAD는 `board_box` 슬라이스 비교를 추가해 상자가 바뀌면 재계산하므로 해결됨. 다만 상자 이동을 직접 재는 회귀 시험은 없다 | 보통 (패치) / HEAD 해결 |
| 4 | `perception/board.py:34-50` | `component_filter`는 성분 bbox 안 `sub`의 로컬 좌표에 `x0,y0`를 더해 기존 `lab==k`의 전역 좌표와 같은 `cov`를 만든다. `out[y0:y0+h, x0:x0+w][sub]=255`은 뷰에 대한 불리언 대입이라 `out[lab==k]=255`와 같다 | 이상 없음 |
| 5 | `perception/board.py:78-90` | `component_board_filter`의 `bincount(lab[keep>0])`는 성분별 `(m & inside).sum()`과 같은 값이고, `area`는 `stats`의 면적, `ok[lab]` 대입도 기존 루프와 동일하다. `n<=1` 조기 반환도 같다 | 이상 없음 |
| 6 | `planning/judge.py:216-225,239-243,272,1106-1109,1593-1597` | `FORK_DEADEND` 기본 `False`. 꺼져 있으면 새 `_branch_probe` 호출은 단락되고 `replan_map`의 `_fork_guard`도 실행되지 않는다. 추가된 것은 카운터/`_prev_pose` 초기화뿐이라 replan·straight_through 경로는 기존과 같다 | 이상 없음 |
| 7 | `planning/judge.py:1494-1650` | 켰을 때의 모든 반복은 유한한 path/후보 목록에 대한 `for`/`while`이고, `local_endpoint` 추적도 `length/step`으로 제한된다. 예외를 내거나 끝나지 않는 경로는 찾지 못했다 | 이상 없음 |
| 8 | `planning/judge.py:239-243` | `fork_edge`, `fork_turn`, `end_extend`는 legacy/허용 집합에 없어 `ValueError`가 난다. 시험은 `fork_edge`만 확인하고 나머지 둘은 코드로 확인했다 | 이상 없음 (시험 커버리지 사소) |
| 9 | `planning/judge.py:1619` | `rel_cur`를 계산한 뒤 사용하지 않는다 | 사소 |
| 10 | `planning/judge.py:200-205` · 변경 파일 목록 | 대회 맵의 선 위치·판 크기·출구 위치를 상수/입력으로 쓰는 코드가 없다(주석의 competition board 설명은 설계 동기일 뿐 입력이 아니다). `planning/`·`control/`·`config/competition.yaml` 변경도 없다 | 이상 없음 |
| 11 | `config/real_board_a.yaml`, `real_board_a_lite.yaml`, `real_board_fork.yaml` · `node_core.py:120,179-194` | 모든 키가 선언되어 있고 타입이 맞다: bool(`roi_crop`, `comp_filter`, `board_mask`), int(`thin_open`, `board_every`, `perf_log_every`), double(`board_margin_cm`, `board_min_inside`, `x_far_flat`), str(`perception`, `rule.method`, `planner`). YAML 파싱으로도 확인(`judge:fork_deadend`는 문자열) | 이상 없음 |
| 12 | `docs/REAL_BOARD_TRIAL.md:44` · `node_core.py:624` | 문서는 시작 로그 `settings:` 줄에서 `planner=judge:fork_deadend`를 확인하라고 하지만 `SETTING_KEYS`에 `planner`가 없고 다른 시작 로그도 planner를 찍지 않는다. 이대로면 fork 활성화를 문서대로 확인할 수 없다. `SETTING_KEYS`에 `planner`를 넣거나 문서를 고쳐야 한다 | 보통 |
| 13 | `docs/REAL_BOARD_TRIAL.md:22-31,82-92,155-166` | 브랜치, launch 인자(`camera_calib`, `x_near`, `extra_params`), 파일명(`calib_real_1204.yaml`, `real_board_a_x08.yaml`, `compare_masks.py`, `stage_times.py`, `real_board_weight.png`, `fork_replay.json`)은 실제와 일치하고 토픽 이름도 맞다. 단 fork 재생 도구 `exit_eval_multi.py`는 저장소에 없어(문서도 "이 PR에 없음"이라고 함) 이 브랜치에서는 재생을 재현할 수 없다 | 사소 |
| 14 | `docs/REAL_BOARD_TRIAL.md` 전체 | `/home/...` 로컬 경로, 메일 주소, 사람 이름이 없다 | 이상 없음 |
| 15 | `review/diff_r3.patch` vs HEAD | 패치가 현재 HEAD(5779732e)보다 오래되어 `board_box` 수정 hunk가 빠져 있다. 보관·재현 전에 패치를 다시 떠야 한다 | 사소 |

고칠 것 있음
