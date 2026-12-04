# 언덕 시야 축소 삭제 + ROI 잘라내기 — C4 검토 (2026-12-05)

검토자 C4(인지, 구현자와 다른 새 인스턴스). 대상 가지 `p/remove-hill-v4-20261205`,
기준 `git merge-base HEAD main` = `1f80e3e5` (main V4). 범위 전체 **148파일 +5880/−3990**.
`src/line_follower/line_follower/`, `config/`, `launch/`의 diff를 줄 단위로 읽었고, 나머지는
삭제 잔재·검증 재현에 필요한 만큼 읽었다. 코드·설정·보고서는 고치지 않았고 이 파일만 새로 쓴다.
임시 스크립트와 산출물은 `experiments/hill_roi/tmp/`(gitignore)에만 두었다. 실험 맵은
`official_real`만 썼다. 기본값·`competition.yaml`은 건드리지 않았다.

**결론: 고칠 것 있음 — 막음 0, 고치면 좋음 4묶음(ROI scale<1 정렬, ROI 뒤쪽 지면 가드,
보류 도구 3개 정리, 낡은 문서/이름). 기본 런타임·배포 설정은 정상.**

> 참고: 작업 지시는 `5fe2a623`을 "삭제" 커밋으로 적었지만, 실제 모듈 삭제는 그 이전
> `c502383a`(`rule_hill`/`rule_plane`), `0ff22a50`(`terrain`/`slope`/지도 언덕 보호),
> `568521db`(노드 파라미터)다. `5fe2a623`은 남은 설정 키·문서와 `stage.py`의 마지막 시야 축소
> 경로를 지운 커밋이다. 그래서 삭제 목록은 `1f80e3e5..HEAD` 전체 diff에서 뽑았다.

---

## 1. 가지 변경 요약 (런타임)

- **시야 축소 경로 제거.** `perception/stage.py`에서 `node.rocking`은 제어 속도 상한용으로만
  계산하고(`stage.py:128`), 시야는 `x_far = min(vision.X_FAR, x_far_flat)` 하나다
  (`stage.py:129`). 흔들림/경사/평대/내리막/지형 프로파일 분기, `crest_guard`, `tipped`,
  `level_pitch`, `terrain.*` 호출, `imu_floor`, `hill_memory`, `slope_y_half`,
  `map_skip_pitch_deg`, `deck_far_crossline`이 모두 사라졌다(`stage.py` diff).
- **IMU 피치 투영은 유지.** `pitch_cam = node.pitch_at(ts)`(`stage.py:123`)를 플러그인·먼 띠·
  장애물에 같은 값으로 넘긴다. `pitch_at`은 3° 초과 시 정지 피치로 폴백한다
  (`node_core.py:343-367`). 이는 "언덕 알고리즘"이 아니라 평지 흔들림 보정이라 요구와 맞다.
- **노드/지도 정리.** `node_core.py`에서 언덕·미끄러짐·고도 파라미터와 `odom` 미끄러짐 보정,
  고도 적분을 삭제하고 `SETTING_KEYS`를 41개로 줄였다(`node_core.py:517-524`).
  `line_map.py`에서 `map_hill_elev`/`deck_far_confirm`/`hill_line` 보호·램프 옆면 정리를
  삭제했고, `update(..., slope='flat', elev=0.0)`는 호환용으로 남겼다
  (`line_map.py:485`, `line_map.py:562`). `perception/__init__.py`에서 `rule_hill`/`rule_plane`
  등록을 지웠다.
- **ROI 잘라내기.** `vision.py`에 `_roi_box`/`roi_row0`/`roi_view`/`bev_roi`가 추가됐고
  (`vision.py:129-195`), `line_mask`, `line_mask_blackhat`, `reject_shaded`가 ROI crop만 warp한다
  (`vision.py:226-370`). `rule.py`는 `remove_thin`/`comp_filter`/`board_mask`를 `r0` 이후
  서브 배열에서 돌리고 전체 BEV로 다시 붙인다(`rule.py:43-59`). 출력 모양·좌표 계약은 그대로다.
- **config/launch.** `rule.yaml`·`robot.yaml`에서 언덕 키가 빠졌고, `x_far_flat` 하나만 남았다.
  `launch/`는 이번 가지에서 변경이 없다(grep 0). `competition.yaml`·`real_board_a*.yaml`·
  `calib_real_1204.yaml`은 승인 범위 밖 변경 없음.

런타임에서 삭제된 이름을 참조해 깨지는 곳은 **없다**(3장). `perception/log.py:56`의 `imu_floor`는
메타 기록용 이름 목록에 남아 있지만 `has_parameter`로 감싸 `None`이 될 뿐 오류가 아니다.

---

## 2. REVIEW_C2 지적 1–9 처리 (53e6e4fe + 9c2eb250 이후 HEAD 기준)

| # | 지적 | 판정 | 근거 |
|---|---|---|---|
| 1 | 실행 확인이 삭제된 `x_far_slope`를 안내 | **해결** | `docs/REAL_ROBOT_SETUP.md:70` `ros2 param get /follower_node x_far_flat` |
| 2 | 시작 프롬프트가 `slope.py`·`terrain.py`·언덕 추적기를 지시 | **해결** | `docs/prompts/perception.md:19` `x_far_flat` + `roi_view`/`bev_roi`만 서술, 6번 읽기 목록에 삭제 모듈 없음 |
| 3 | 현재 상태 문서가 `crest_guard`·`tipped`·`map_hill_elev`·`terrain`을 현재형으로 서술 | **해결** | `docs/PERCEPTION_STATUS.md:58` "삭제됨(12-05…)", `:64` 삭제 명시. `:40,65`는 날짜 박힌 과거 기록 |
| 4 | 구조 문서 파일 목록에 `terrain.py` | **해결** | `docs/architecture/ARCHITECTURE_SPEC.md:83`, `docs/architecture/LAYERED_SPEC.md:45`에 `terrain.py` 없음(grep 0) |
| 5 | 실험 도구의 삭제 키/모듈 참조 | **부분** | `realtime_map_video.py:40-43`(`map_hill_elev` 없음), `map_identity.py:7`, `deckfar_cpu_eval.py:125`(키를 걸러냄), `deck_far_eval.py:145`(pop 후 `LineMap`)는 해결. **`v10_hill_pathmap_eval.py:46,48`은 아직 `map_hill_elev=True`** → 실행 시 TypeError |
| 6 | 삭제 모듈을 import하는 언덕 도구 | **부분** | 15개 중 12개 `git rm`. 남은 3개 + 추가로 `hillpack_failure_eval.py`가 깨진 채 남음(4장) |
| 7 | RESULT의 그림 크기 불일치 | **해결** | `experiments/hill_roi/RESULT.md:125` "220 KB가 가장 큼" |
| 8 | G3 표의 taskset 혼합 | **해결** | `experiments/hill_roi/RESULT.md:50` teleop 미적용 주석 |
| 9 | `remove_wide`/`cut_thick`는 슬라이스 전 전체 BEV, obstacle/dl/depth/far_band는 전체 화면 | **정보(의도적)** | `rule.py:30,35`가 `r0` 슬라이스(`:43`)보다 먼저, `obstacle.py:29`, `dl.py:42`, `depth.py:99`, `vision.far_band_mask`는 전체 warp. 모두 기본 꺼짐/대체 플러그인이라 기본 `rule` 경로 요구는 충족 |

---

## 3. 삭제 잔재 (grep) 와 YAML

삭제 목록(전체 diff에서 추출): 모듈 `terrain.py`, `perception/{slope,rule_hill,rule_plane}.py`;
심볼 `SlopeTracker`, `HillMemory`, `crest_corridor`, `crest_ground`, `descent_recovering`,
`deck_near_rows`, `deck_far_connected`, `middle_band`, `stage.tipped/level_pitch/deck_far_crossline/
_shape_filters`, `terrain.*`; 설정 키 `test_fixed_view.REMOVED_HILL_KEYS`의 44개
(`x_far_slope`, `crest_guard`, `map_hill_elev`, `deck_*`, `hill_*`, `imu_slip*`, `imu_floor*`,
`elev_*`, `rise_cut*`, `x_far_unsteady`, `view_switch`, `steady_pitch_deg`, `terrain_*` 등).

### 3-1. 분류

| 분류 | 파일:줄 | 내용 |
|---|---|---|
| **런타임에서 깨짐** | 없음 | `src/line_follower/line_follower/`·`config/`·`launch/`에 삭제 모듈/키 참조 0. `split/*`·`direct_follower_client`는 `getattr(node,'elev',0.0)`, `slope_state='flat'` 자기 설정만 씀 |
| **도구만 깨짐** | `experiments/eval/hill_phase_eval.py:26,28` | `from line_follower import terrain` / `perception.slope` import → ImportError |
| | `experiments/eval/stage_bench.py:20` | `from line_follower import ..., terrain` → ImportError (`:243-246`도 삭제된 `pipeline.slope/hill_memory/stage._shape_filters`) |
| | `experiments/eval/hillpack_failure_eval.py:18` | `from line_follower.perception.stage import ... tipped` → ImportError (`:16`도 `hill_phase_eval`) |
| | `experiments/eval/hillpack_planner_ablation.py:16-17` | `hillpack_failure_eval` 경유로 연쇄 ImportError |
| | `experiments/eval/v10_hill_pathmap_eval.py:46,48` | import는 되지만 `LineMap(**{..., 'map_hill_elev': True})`에서 `TypeError` |
| | `experiments/eval/test_hill_phase_eval.py:6` | `hill_phase_eval` import → 수집 실패 |
| | `experiments/eval/deckfar_cpu_eval.py:125` | `map_hill_elev`를 걸러내기만 함 → 오류 없음(정리 권장) |
| | `experiments/eval/deck_far_eval.py:145,246-247,266` | `deck_far_connected`는 이 도구의 로컬 옵션이고 `LineMap` 전에 pop → 오류 없음 |
| | `experiments/eval/crest_guard_figure.py:29,54,60,64`, `map_video.py:103` | 파일명/라벨에 `crest_guard`만 남음, import/키 없음 → 오류 없음(이름만 낡음) |
| **문서만 낡음** | `docs/VERSIONS.md:20,22,24,28,31,103-117,273,281,443-456,476,481,497-506,507,537,539,541` | 날짜 박힌 버전·실험 기록. 당시 설정 서술이라 실행 설정은 아니다. 팀 방침(RESULT)대로 역사 기록은 보존 가능하나 삭제 도구(`:507`)와 현재 기본값(`prompts`)은 주의 |
| | `docs/prompts/perception.md:13` | "지금 기본 **V7-NearBlackhat640Wide**" — 현재 기본은 V10(AGENTS.md·rule.yaml). C2 지적 2와 별개의 낡은 값 |
| | `docs/OPEN_SOURCE_SURVEY.md:201,234,251,269,280,283,287,291`, `docs/MASTER_PLAN.md:59`, `docs/PROGRESS_REPORT.md:81,86`, `docs/PROGRESS_REPORT.html:113,138` | 과거 조사·보고서 |
| | `experiments/hill_off/HILL_INVENTORY.md`, `experiments/hill_off/RESULT.md`, `experiments/hill_delete_v4/RESULT.md` | 삭제 전 인벤토리·실험 기록 |
| | `experiments/reports/perception.md:153-154,158,222-224,237,343-347,367-373,462-466,535` | `hill_phase_eval.py` 명령이 남음(역사 보고서). 도구를 지우면 이 줄은 죽은 명령 |
| | `experiments/reports/deckfar_cpu.md:79,90` | `deckfar_cpu_eval` 경유 `v10` 참조. v10을 고치면 유효 |
| **문제 없음(다른 뜻)** | `experiments/follower.py:106,150-153,809`, `experiments/dl/follower_dl.py` | `self.terrain` = IMU 중력 기준선(지형 투영 아님) |
| | `experiments/dl/{geometry,collect,train}.py`, `experiments/worlds/{gen_world,gen_plan_cases}.py`, `experiments/isaac/json_to_usd.py` | 세계 지오메트리/경사 |
| | `tools/check_d07.py:156-157` | `slope` 지역 변수(피치 프레임) |
| | `.github/pull_request_template.md:22`, `src/line_follower_tests/test/test_d05_groundtruth.py:29` | 실습 `check-drive`의 hill 구간 / D-05 정답 경로 `hill_entry` |
| | `src/.../line_map.py:80,485,562`, `split/common.py:61,73`, `split/control_node.py:26,48` | `slope`는 지금도 지원하는 관측 출처 태그(provenance/no-line)일 뿐 삭제 대상 아님 |
| | `experiments/planning_logs/**/meta.json:28` | 과거 로그 데이터의 `imu_floor` 메타(설정 파일 아님) |
| | `experiments/isaac/params/crest_guard.yaml` | 내용은 `map_*`만 남은 유효 YAML. **파일 이름만 낡음**(realtime_map_video 기본 overlay로 계속 쓰임) |

### 3-2. YAML 잔존 키

- 추적 중인 YAML **89개 전부 파싱 성공, 삭제 키 0개**(`config/` 10개 + `experiments/isaac/params/`
  + 기타). `git ls-files '*.yaml' '*.yml'` 대상 스크립트로 확인.
- 옛 키가 남은 곳은 **gitignore된 옛 소스 스냅샷**(`experiments/hill_delete_v4/out/main_src/...`)뿐이고
  배포 대상이 아니다.
- ROS 2에서 선언 안 된 파라미터 override는 **오류 없이 무시**된다. 이 PC에 rclpy/ROS 2가 없어
  실제 기동은 확인하지 못했으므로 이 동작은 **추정**이다. 다만 `test_fixed_view.py`가 (1) 배포
  config 5개에 삭제 키 0, (2) 노드가 삭제 키를 선언하지 않음, (3) 배포 config의 모든 키가 선언됨을
  검사해 조용한 무시를 막는다. 현재 pytest에서 통과.

---

## 4. 삭제 보류한 깨진 언덕 도구 3개

공통 확인: 세 파일 모두 `python -m py_compile`은 **통과**(문법 문제 아님). 실제 import는
`PYTHONPATH=src/line_follower:experiments/eval` 기준으로 확인했다(스크립트가 `sys.path`에
자기 폴더를 넣지만, `hill_phase_eval`은 `deck_far_eval`을 직접 import하므로 eval 폴더가 필요).

| 도구 | 참조 파일:줄 | py_compile | 실제 import | 권고 |
|---|---|---|---|---|
| `hill_phase_eval.py` | `experiments/eval/test_hill_phase_eval.py:6`; `experiments/eval/hillpack_failure_eval.py:16`; `experiments/eval/hillpack_planner_ablation.py:16`; `experiments/reports/perception.md:153-154,158,222-224,237,343-347,367-373,462-466,535` | 통과 | **ImportError** (`line_follower.terrain`) | **(가) 삭제** |
| `v10_hill_pathmap_eval.py` | `experiments/eval/deckfar_cpu_eval.py:14`(import), `:125`; `docs/VERSIONS.md:507`; `docs/PERCEPTION_STATUS.md:65`; `experiments/reports/deckfar_cpu.md:79,90` | 통과 | import OK, 실행 시 **TypeError** | **(나) 키만 제거** |
| `stage_bench.py` | `docs/JETSON_BENCH.md:9,12`; `docs/VERSIONS.md:541` | 통과 | **ImportError** (`line_follower.terrain`) | **(나) 언덕 계측만 제거** |

CI(`.github/workflows/ci.yml`)와 `src/line_follower/test`, `.sh`는 세 도구를 참조하지 않는다
(grep 0). 그래서 셋 다 "CI를 막는" 실패는 아니다.

### 4-1. `hill_phase_eval.py` → (가) 삭제

언덕 위상(ascent/up_crest/deck/…) 채점 전용이고 `terrain`·`slope`에 깊게 의존한다. 딸린
도구도 이미 깨졌거나 언덕 전용이다. 구현자가 그대로 따라 할 변경:

1. `git rm experiments/eval/hill_phase_eval.py experiments/eval/test_hill_phase_eval.py`
2. `git rm experiments/eval/hillpack_failure_eval.py` — `stage.tipped`도 이미 없어 독립적으로 깨짐.
3. `git rm experiments/eval/hillpack_planner_ablation.py` — `hillpack_failure_eval` 의존.
4. `experiments/reports/perception.md`는 날짜 박힌 역사 보고서라 숫자를 고치지 말고, 위 명령
   줄(153-154, 222-224, 343-347, 367-373, 462-466, 535) 앞에 "이 절의 `hill_phase_eval`/
   `hillpack_*` 도구는 2026-12-05 언덕 삭제로 제거됨" 한 줄을 넣거나 해당 명령 블록만 지운다.
5. `hill_zone_eval`/`test_hill_zone_eval`은 별개(경사 구간 GT 유틸)라 이 작업 범위가 아니다.

### 4-2. `v10_hill_pathmap_eval.py` → (나) 삭제 키만 제거

`deckfar_cpu_eval.py`가 이 파일의 `load_run`/`map_quality`/`CONDITIONS`를 재사용하므로 지우면
`deckfar`가 깨진다. 지운 기능은 `map_hill_elev` 하나뿐이라 최소 수정으로 살린다.

1. `experiments/eval/v10_hill_pathmap_eval.py:46`
   `'V10_raw': dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3,\n                    map_hill_elev=True),`
   → `'V10_raw': dict(map_near_priority=True, map_near_margin=0, map_far_confirm=3),`
2. 같은 파일 `:48` `map_hill_elev=True, map_path_map=True,` → `map_path_map=True,`
3. 문서 문자열 `:6-7`의 `+ map_hill_elev` 두 곳 제거.
4. `experiments/eval/deckfar_cpu_eval.py:125`
   `map_opts = {k: v for k, v in v10.CONDITIONS['V10_raw'].items() if k != 'map_hill_elev'}`
   → `map_opts = dict(v10.CONDITIONS['V10_raw'])`
5. 확인: `PYTHONPATH=src/line_follower:experiments/eval python -c "import v10_hill_pathmap_eval as v; from line_follower.line_map import LineMap; LineMap(**v.CONDITIONS['V10_raw'])"`
   → 오류 없음.

### 4-3. `stage_bench.py` → (나) 언덕 계측만 제거

Jetson 단계별 처리 시간 벤치(`docs/JETSON_BENCH.md`)로, 본체는 `PerceptionStage`+`LineMap`을
재생하는 **일반 도구**다. 깨지는 부분은 `terrain` import와 삭제된 단계 계측 4줄뿐이다.

1. `experiments/eval/stage_bench.py:20`
   `from line_follower import node_core, terrain, vision` → `from line_follower import node_core, vision`
2. 같은 파일 `:243-246` 네 줄 삭제:
   ```
   ('hill/terrain', pipeline.slope, ('update',)),
   ('hill/terrain', pipeline.hill_memory, ('update', 'mask')),
   ('hill/terrain', terrain, ('estimate', 'line_mask_profile')),
   ('hill/terrain', stage, ('_shape_filters', 'middle_band')),
   ```
3. `TIMINGS`(`:206`)의 `'hill/terrain'` 라벨은 그대로 둬도 된다. `elapsed`가 `defaultdict(int)`라
   계측하지 않은 성분은 0 ms로 출력된다. 라벨까지 지우려면 `samples` 튜플 길이 계산
   (`TIMINGS[1:6]`)을 함께 고쳐야 하므로 건드리지 않는 편이 안전하다.
4. `:97` `self.slope_state='flat'`, `:276` `SLOPE_CODES`는 남아 있는 호환 필드/상수라 유지.
5. 확인: `PYTHONPATH=src/line_follower python experiments/eval/stage_bench.py <official_real RUN> --frames 30`.

권고 요약: **hill_phase_eval=(가), v10_hill_pathmap_eval=(나), stage_bench=(나)**. 셋 다
기본 런타임/CI와 무관하므로 "막음"은 아니지만, 저장소에 깨진 채 두지 않으려면 위 정리가 필요하다.

---

## 5. ROI 잘라내기 warp 정확성

`stage.py:115-116`이 **전체 프레임을 먼저 undistort**하고, 플러그인은 그 undistorted 프레임에서
ROI 행·열을 자른다. `_roi_box`/`roi_view`는 `ground_to_image`(roll 포함)로 full-res 픽셀 박스를
계산하고, `H_full`에 dest 행 `-r0`, src 열·행 `-(u0,v0)` 평행이동을 합성한다
(`vision.py:157-189`). 그래서 왜곡 보정과 roll은 "먼저 전체 undistort → 픽셀 좌표로 crop →
평행이동한 호모그래피" 순서가 맞다.

확인 스크립트: `experiments/hill_roi/tmp/roi_check.py` (전체 경로 `bev_warp`+`blackhat_bev`와
ROI 경로 `line_mask_blackhat`/`line_mask`를 비교). 명령 예:
`X_MAX=1.0 PYTHONPATH=src/line_follower python experiments/hill_roi/tmp/roi_check.py`.

| 경우 | 조건 | 결과 |
|---|---|---|
| 기준 | 기본 env, `x_max=1.3` | 선·유효 **비트 동일** |
| (a) env 변경 | `LF_X_FAR=2.2 LF_Y_HALF=1.2 LF_X_NEAR=0.20`, `LF_X_FAR=1.0 LF_Y_HALF=0.5 LF_X_NEAR=0.40` | 둘 다 **비트 동일** |
| (a) 좁은 시야 | `LF_X_FAR=0.5 LF_Y_HALF=0.3`, `x_max=0.5` | **비트 동일** |
| (b) 실측 보정 | `calib_real_1205` 값(fx 499.60, cx 318.09, cy 250.94, dist `[0.1503,-0.2637,-0.0009,0.0017,0]`, cam_h 0.1141, pitch 0.018701, roll -0.006789)을 임시 YAML로 넣고 undistort 후 비교 | **비트 동일** — dist·roll 있어도 crop 좌표/순서 맞음 |
| (c) scale<1 | `near_scale=0.5`(`SCALE=0.5`), `x_max=1.0` | **불일치**: valid 불일치, 선 53칸 차이 |
| (d) 극단 `x_max` | `x_max=0.40`(작게), `x_max=5.0`(>X_FAR) | 둘 다 **비트 동일** |
| (d) 극단 `LF_X_NEAR` | `LF_X_NEAR=0.10`, `x_max=1.0` | **불일치**: `_roi_box`가 영상 위/전체로 벌어지고 선 430칸 차이. `LF_X_NEAR=0.16`부터 동일 |

### 5-1. 실제 문제 1 — `near_scale<1`에서 crop→resize vs resize→crop

`roi_view`는 full-res `gray`에서 `crop`한 뒤 `scale`로 줄인다(`vision.py:165-167`). 기존 전체
경로는 전체 영상을 먼저 줄인 뒤 warp했다. `INTER_AREA`는 crop 원점이 축소 블록 경계에
정렬되지 않으면 결과가 달라진다. `x_max=1.0`에서 `roi_box`의 `v0`가 홀수(301)라 `scale=0.5`일 때
53칸이 달라졌다. `v0`를 짝수로 맞춘 crop은 **비트 동일**이었다(임시 스크립트로 확인).

- 심각도: **고치면 좋음**(기본 `near_scale=1.0`, 배포 config에 0.5 설정 없음).
- 고칠 곳: `vision.py:165-167` 앞에서 `scale != 1.0`이면
  `blk = int(round(1.0/scale)); u0 -= u0 % blk; v0 -= v0 % blk`로 crop 원점을 블록에 맞춘다.
- 재현: `SCALE=0.5 X_MAX=1.0 PYTHONPATH=src/line_follower python experiments/hill_roi/tmp/roi_check.py`

### 5-2. 실제 문제 2 — ROI가 카메라 뒤 지면을 포함할 때

`_roi_box`는 `x_near = max(0.0, X_NEAR - margin*RES)`를 쓴다. `X_NEAR - 0.08 <= CAM_X(0.076)`
이면(= `X_NEAR <= ~0.156 m`) crop 박스가 카메라 뒤/지평선 위 지면점까지 벌어져, 전체 warp가
쓰는 하단 행을 crop이 놓친다. `X_NEAR=0.15`에서 선 442칸 차이, `0.16`부터 동일. 배포 값은
`0.31`(기본)·`0.35`(real_board_a)이라 **런타임 기본은 안전**하다.

- 심각도: **고치면 좋음**(비정상 env에서만).
- 고칠 곳: `vision.py:129-148` `_roi_box`에서 네 모서리의
  `zc = (x - CAM_X)*cos(theta) - CAM_H*sin(theta)`를 보고 하나라도 `<= 0`이면
  `return 0, W, 0, H`(전체 프레임 폴백). 그러면 항상 전체 경로와 같아진다.
- 재현: `LF_X_NEAR=0.10 X_MAX=1.0 PYTHONPATH=src/line_follower python experiments/hill_roi/tmp/roi_check.py`

### 5-3. 영상 크기 (c) 보충

`stage.py:106-108`가 640×480이 아닌 프레임을 **먼저 640×480으로 resize**하므로 런타임 프레임
크기는 항상 `vision.W/H`다. 따라서 (c)는 "해상도가 다른 원본"이 아니라 위의 `near_scale`
경로로만 ROI에 들어온다. 플러그인을 640×480이 아닌 배열로 직접 호출하는 것은 지원 경로가
아니다(`_ONES`/`_roi_box`가 `W,H` 상수 기준). 12-05 보정 파일은 640×480 기준 값이라 문제 없다.

---

## 6. 검증 재현

- **pytest**: `PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test`
  → **214 passed, 6 skipped** (21.08 s, 1회). RESULT/C2와 일치.
- **G1 지도 해시**: 저장된 `experiments/hill_roi/out/*.npz`를 독립 스크립트로 다시 풀어 비교
  (`experiments/hill_roi/tmp/repro_g1.py`, `compare_roi.py` 재실행). 5개 bag 모두
  `line_diff=0`, `valid_diff=0`, `grid` 동일, 지도 해시 동일:
  `v4_221725 3b3842b3a7959a0d`, `fwd_222546 9dcab5873f6a4bab`, `rev_224028 7da1a39027cce977`,
  `fwd_230704 029d999e9b5cfa6f`, `teleop_192753 ab554aedfd93b7b9`. RESULT와 같다.
  단, 새 bag 덤프가 아니라 **저장 산출물 재계산**이다.
- **G2**: 같은 npz의 `view` 최소값이 5개 모두 `1.000` → RESULT와 같다.
- **G4 마스크 해시**: `experiments/hill_roi/official_roi.py`를 현재 코드로 **다시 실행**
  (`nice -n 19`, official_real AB/BA). AB `cae0e73ca581dec6`(503프레임, 조각 2.107),
  BA `4d00da8c49023082`(457프레임, 조각 1.672) — RESULT와 **동일**. 절대 시간은
  1.17/1.12 ms(전 1.27/1.22)로 달라졌다(부하 의존, GATE는 마스크 동일만 요구). **1회 실행, 반복 없음 = 미확인.**
- **G3 처리 시간**: 다시 돌리지 않았다(재-dump에 bag 전체 재생 필요). **재현 안 함.**
- 실험 맵은 `official_real`만 사용했다. 폐루프 완주율·Jetson 실측은 **재현 안 함**.

---

## 7. 그림 4장 (`experiments/hill_roi/fig_*.png`)

`file`과 PNG 청크 직접 파싱으로 확인.

| 파일 | 크기 | 텍스트 메타데이터 | 로컬 경로/메일 |
|---|---:|---|---|
| `fig_roi_area.png` | 220,330 B (215 KB) | `Software: Matplotlib 3.10.9, https://matplotlib.org/` | 없음(URL 안의 골뱅이 기호 하나뿐) |
| `fig_corner_map.png` | 50,770 B (50 KB) | 같음 | 없음 |
| `fig_view_series.png` | 78,382 B (77 KB) | 같음 | 없음 |
| `fig_time.png` | 43,468 B (42 KB) | 같음 | 없음 |

- 모두 **512 KB 이하**. PNG 청크는 `IHDR/tEXt/pHYs/IDAT…/IEND`뿐이고 EXIF/ICC/로컬 경로 없음.
- 사람이 찍힌 카메라 영상 포함 여부는 내가 판정하지 않는다 → **리드 확인 필요**
  (`fig_roi_area.png`는 카메라 상단을 가렸다고 RESULT에 적혀 있으나, 원본 사용 동의 여부는 별도).

---

## 8. 최종 판정

**고칠 것 있음 (막음 0, 고치면 좋음 4묶음).**

| 심각도 | 파일:줄 | 내용 |
|---|---|---|
| 고치면 좋음 | `src/.../vision.py:165-167` | `near_scale<1`에서 crop 원점을 축소 블록에 정렬(문제 5-1). 기본 1.0이라 런타임 영향 없음 |
| 고치면 좋음 | `src/.../vision.py:129-148` | `_roi_box`에 카메라 뒤 지면 가드(문제 5-2). 배포 `X_NEAR` 0.31/0.35는 안전 |
| 고치면 좋음 | `experiments/eval/hill_phase_eval.py` 외 3개 | 4장 권고대로 삭제(가)/키 제거(나). CI·런타임 무관 |
| 고치면 좋음 | `docs/prompts/perception.md:13` | 기본 버전이 V7로 적힘(현재 V10). 이름만 낡음 |
| 정보 | `rule.py:30,35` 등 | `remove_wide`/`cut_thick`·obstacle/dl/depth/far_band 전체 warp는 의도적 유지(C2 9) |

기본 런타임(언덕 삭제 + 고정 시야 + ROI warp)은 요구대로 동작하고, 실측 보정(dist+roll)과
G1/G2/G4 수치도 재현된다. 위 항목은 모두 비기본 경로/실험 도구/문서 정리라 **막는 결함은 없다.**
push 전에 4장 도구 정리와 5-1/5-2 가드 중 최소한 도구 정리는 하는 편을 권한다.

C4_DONE
