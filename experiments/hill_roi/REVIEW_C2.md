# 언덕 시야 축소 삭제 + 관심 영역(ROI) 잘라내기 — C2 검토 (2026-12-05)

검토자 RC2(작성자와 다른 인스턴스). 대상: `git diff 1f80e3e5..HEAD` 전체(127파일, +5738/−2418),
`experiments/hill_roi/{GATE.md,RESULT.md,*.png}`, `test_*.py`. 코드·설정·보고서는 고치지 않았다.
환경: 이 저장소 루트, `/home/rvlab/miniforge3/envs/lf_b_dl/bin/python`. 실차 bag은 읽기 전용 symlink.

## 1. 시야를 줄이던 경로 (grep)

`x_far_slope|on_deck|deck_xfar|x_far_unsteady|crest_guard|x_far_descent|deck_model|deck_far*|
hill_memory|map_hill_elev|elev_*|imu_floor|imu_slip*|view_switch|rise_cut*|slope_y_half|
terrain_*|x_far_climb|x_far_terrain|map_skip_pitch_deg|steady_pitch_deg` 로 grep.

- `src/line_follower/line_follower/`·`config/*.yaml`·`launch/*.py`·`experiments/isaac/params/*.yaml`:
  **0건**(구현 코드·기본 설정·오버레이 모두). `rule_hill.yaml`·`rule_plane.yaml`도 삭제됨.
- `experiments/isaac/params` 73개 + `config` 10개 = 83 YAML 전부 파싱되고 지운 키 0개.
- 시야는 `stage.py:128`에서 `x_far = min(vision.X_FAR, x_far_flat)` 하나로 고정.
- IMU 피치 투영은 남아 있다: `node_core.py:344-357`(`pitch_at`), `stage.py:120`(`pitch_cam = node.pitch_at(ts)`),
  `far_band`·`obstacle`에도 같은 `pitch_cam` 전달.
- `node.rocking`은 `stage.py:128`에서 계산만 하고 시야·`map.update`에는 안 쓴다. 읽는 곳은
  `node_core.py:443`(제어 속도 상한)과 split 메시지뿐 → 요구와 일치.
- 남은 것은 **문서·실험 도구**뿐(아래 표 1–6). 런타임/기본 설정에는 없음.

## 2. ROI 잘라내기 (vision.py·rule.py)

- `vision.roi_view/_roi_box/bev_roi`는 프레임마다 `theta`로 지면 사각형(`x_near..x_far_flat`,
  `±y_half`) + 여유의 투영 박스를 다시 계산하고, 카메라 영상에서 그 행·열만 crop한다.
  호모그래피는 `H_full`에 dest 행 `-r0`, src 열·행 `-(u0,v0)` 평행이동을 합성해 서브 BEV에 warp한 뒤
  전체 BEV 배열 `r0:`에 다시 붙인다. 출력 모양·좌표는 그대로다(계약 유지).
- `r0 = roi_row0(x_max) = (X_FAR-x_max)/RES - ROI_MARGIN`. `rule.py`의 슬라이스와 `bev_roi` 내부 r0가
  같은 함수라 어긋나지 않는다. `x_max=X_FAR`면 r0=0으로 전체와 동일.
- black-hat·threshold·`reject_shaded` 모두 `bev_roi`/`roi_view`만 사용하고, `thin_open`·`comp_filter`·
  `board_keep`/`component_board_filter`는 슬라이스된 서브 배열에서만 돈다. `board_mask`도
  `bev_roi(bgr,…)`로 ROI만 warp. `rule.roi_crop` 같은 전체화면 옵션은 없다.
- 영상 밖으로 나가는 경우: `_roi_box`가 `[0,W]×[0,H]`로 clip하고, 퇴화(폭·높이 <2) 또는 비유한이면
  전체 화면으로 안전 폴백. 지면점이 카메라 뒤로 가는 경우는 `pitch_at`이 3° 초과 시 정지 피치로
  대체하므로 실제 입력에서 생기지 않는다.
- 여유 16칸 근거(주석·RESULT): VIEW_ERODE 7→3, bh_kernel 9→4(`kernel2` 최대 ~10), board medianBlur 11→5
  + board margin 2.5 cm→5, thin_open 3→1, 이중선형 1–2 → 최대 12, 여유 16. 타당. (먼 쪽 여유 행은
  `valid=0`이라 필터에서 중앙값 바닥으로 채워지므로 전체 경로와 같게 동작한다.)
- `test_roi_crop.py`가 전체화면 `bev_warp`+`blackhat_bev`와 ROI 경로의 `valid`/`line`이 비트 단위로
  같음을 검사하고, `test_roi_valid_mask_reaches_the_fixed_far_range`가 G2를 검사한다. 통과.

## 3. 지운 키로 인한 KeyError/AttributeError

- 83 YAML 파싱·잔존 키 0. `node_core.SETTING_KEYS` 41개 전부 선언됨(미선언 0) — `log_settings`도
  try/except라 시작 오류 없음.
- `split/{perception_node,map_node,planning_node,control_node,common}.py`는 `getattr(node,'elev',0.0)`,
  `getattr(node,'slope_state','flat')`, `slope_state='flat'` 자기 설정만 써서 안전.
  `experiments/isaac/direct_follower_client.py`도 import·속성 안전(`slope_state='flat'`, `getattr`).
- `experiments/real_board_trial/{official_frames,replay_bags}.py` import 정상(G4 방식 재현 가능).
- **pytest**: `PYTHONPATH=src/line_follower … -m pytest -q src/line_follower/test`
  → **214 passed, 6 skipped** (47.6 s). RESULT의 214/6과 일치.

## 4. GATE G1–G4 재현 (일부 재실행)

- **G1**: 저장된 `out/*.npz`로 `compare_roi.py` 재실행 → 5개 bag 모두 RESULT와 동일
  (`line_same 1.000`, `valid_same 1.000`, 99 % 미만 0, IoU 1.0, 지도 해시 동일, view 1.0, shrink 0).
  추가로 teleop 1개를 old/new **다시 덤프**(`roi_dump.py`, 297프레임)해 독립 재현:
  선/유효 일치 1.000, IoU 1.0, 지도 `ab554aedfd93b7b9` 동일, view_min 1.000, 줄어든 프레임 0.
- **G2**: `fwd_222546` old/new `view_min=1.000`, `view<0.994` 0프레임. 언덕삭제 전 스냅샷은
  1,460프레임 중 1,421프레임이 0.994 m 미만 → 고정 1.0 m 확인.
- **G3**: GATE 대상 `fwd_222546`은 `taskset -c 15`로 돌린 로그(`run.log:2881,2884`)가 있고
  compare에서 평균 8.44→7.43 ms, p95 11.26→9.77 ms로 둘 다 감소 → 통과.
- **G4**: `official_roi.py`를 새 코드로 재실행 → AB `cae0e73ca581dec6`/BA `4d00da8c49023082`,
  조각 수 2.107/1.672로 RESULT와 동일. 절대 시간은 부하에 따라 달라짐(1.52/4.20 ms vs 1.27/1.72 ms)이나
  GATE는 마스크 동일만 요구.

## 5. 지적 표

| # | 파일:줄 | 지적 | 심각도 |
|---|---|---|---|
| 1 | `docs/REAL_ROBOT_SETUP.md:70` | 실행 확인 절차가 삭제된 `x_far_slope`를 `ros2 param get`으로 안내 → 지금은 실패. `x_far_flat`으로 바꿔야. H2 지적 9가 아직 남음(운영자 대면) | 보통 |
| 2 | `docs/prompts/perception.md:15,19,34` | 인지 AI 시작 프롬프트가 삭제된 `perception/slope.py`·`terrain.py`를 읽기/작업 대상으로, 19번은 "언덕 추적기 확인"을 지시. RESULT의 "prompts/perception.md 고쳤다"와 불일치 | 보통 |
| 3 | `docs/PERCEPTION_STATUS.md:58-59,64` | 현재 상태 문서 본문이 `crest_guard`를 "옵션"으로, `tipped`·`map_hill_elev`·`terrain.line_mask_profile` 변경을 현재형으로 서술. 1장만 갱신됨 | 사소 |
| 4 | `docs/architecture/ARCHITECTURE_SPEC.md:83`, `docs/architecture/LAYERED_SPEC.md:45` | 인지 파일 목록에 삭제된 `terrain.py`가 남음 | 사소 |
| 5 | `experiments/eval/realtime_map_video.py:42,106` | `MAP_KEYS`에 `map_hill_elev`가 남아 `params[...]` KeyError / `LineMap` 미지원 kwarg. 같은 부류: `hill_miss_diag.py:31`, `v10_hill_pathmap_eval.py:46,48`, `hill_lookahead.py:28`, `map_identity.py:7,12`, `deckfar_cpu_eval.py:131`(`map_deck_far_confirm`), `deck_far_eval.py:44`. 실험 도구라 런타임·CI 영향 없음 | 사소 |
| 6 | `experiments/eval/{hill_phase_eval,v4_offline,climb_view_oracle,descent_exit_replay,terrain_isaac,hill_transition_eval,descent_view_offline,terrain_offline,crest_camera_eval,hill_cpu_eval,hill_deck_replay,stage_bench}.py` | 삭제된 `line_follower.terrain` / `line_follower.perception.slope` import → ImportError. 언덕 기능 삭제로 용도가 끝난 도구이나 남아 있음 | 사소 |
| 7 | `experiments/hill_roi/RESULT.md:123` | "fig_roi_area.png 296 KB가 가장 큼"이 마지막 커밋(220 KB)과 불일치. 512 KB 이하 자체는 참 | 사소 |
| 8 | `experiments/hill_roi/RESULT.md:73-79` | G3 표에 `taskset` 미적용 teleop(로그 `run.log:2875,2878`)을 "PC 1코어 taskset -c 15" 표에 같이 적음. GATE 대상(fwd)은 적용(2881/2884)이라 판정 영향 없음 | 사소 |
| 9 | `src/.../perception/rule.py:29-36`, `obstacle.py:29`, `dl.py:42`, `depth.py:99`, `vision.far_band_mask` | `remove_wide`/`cut_thick`는 슬라이스 전 전체 BEV에서, obstacle/dl/depth/far_band는 여전히 `bev_warp` 전체 화면. 모두 기본 꺼짐·대체 플러그인이라 기본 rule 경로의 ROI 잘라내기 요구는 충족 | 정보 |

## 6. 결론

- 오너 지시의 **기본 동작**은 구현됐다: 시야 축소 경로·언덕 상태 기계·관련 키가 런타임·설정·오버레이에서
  사라졌고, 시야는 `x_far_flat` 하나, IMU 피치 투영은 유지된다. ROI crop은 homography 평행이동·clip·
  프레임별 재계산이 맞고 전체 경로와 비트 단위로 같다(G1/G4).
- G1–G4는 재현됐고 pytest는 214 passed / 6 skipped다. 런타임 `AttributeError`/`KeyError` 위험은 없다.
- 남은 것은 문서(운영·시작 프롬프트·현재 상태·구조 문서)의 낡은 언덕 안내와, 삭제된 모듈/키를 쓰는
  옛 실험 도구다. 기본 동작을 막는 결함은 아니지만 정리는 필요하다.

고칠 것 있음
