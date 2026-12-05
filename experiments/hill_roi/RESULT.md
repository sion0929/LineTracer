# 언덕 시야 축소 삭제 + 관심 영역(ROI) 잘라내기 — 결과 (C2)

브랜치 `p/remove-hill-v4-20261205`. 기준 = `GATE.md`를 커밋한 시점의 HEAD(언덕 알고리즘은 이미
앞 커밋에서 삭제됨). 설정 `config/real_board_a.yaml`, 카메라 `calib_real_1204.yaml`,
`LF_X_NEAR=0.350`, 시야 `x_far_flat=1.0`. 실차 bag은 읽기 전용 symlink
(`experiments/hill_roi/in_bags*` → `<저장소 밖 bag 폴더>`)로 읽었다.

**한 줄 결론:** 시야를 줄이는 마지막 경로(흔들림에 따른 먼 띠 게이트)를 지우고, 카메라 영상에서
관심 영역이 투영되는 행만 잘라 BEV 변환·블랙햇·얇은표시·조각·판 필터를 그 안에서만 돌렸다.
실차 bag 5개 5,953프레임에서 **선·유효 마스크가 ROI 안에서 100 % 동일**(IoU 1.0), **최종 지도
해시도 5개 모두 동일**했다. 시야 축소 프레임 0. 1 m 시야 bag 4개에서 처리 시간은 평균
6.76–7.43 ms(전 6.76–7.92), p95 7.75–9.77 ms(전 8.52–11.06)로 줄었다.

## G1 — 마스크·지도 동등성 (ROI 안)

같은 bag·같은 프레임(2프레임마다), ROI = BEV 행 `x 0.35–1.0 m`, 전체 열. 기준 코드
`tmp/main_src`(HEAD 소스) vs 바뀐 코드.

| bag | 프레임 | 선 일치율 | 유효 일치율 | 99 % 미만 프레임(선/유효) | 선 IoU 평균(최소) | 지도 해시 전/후 | 지도 IoU |
|---|---:|---:|---:|---:|---:|---|---:|
| v4_221725 | 2142 | 1.000 | 1.000 | 0 / 0 | 1.000 (1.000) | `3b3842b3a7959a0d` / 같음 | 1.0 |
| fwd_222546 | 1460 | 1.000 | 1.000 | 0 / 0 | 1.000 (1.000) | `9dcab5873f6a4bab` / 같음 | 1.0 |
| rev_224028 | 1165 | 1.000 | 1.000 | 0 / 0 | 1.000 (1.000) | `7da1a39027cce977` / 같음 | 1.0 |
| fwd_230704 | 889 | 1.000 | 1.000 | 0 / 0 | 1.000 (1.000) | `029d999e9b5cfa6f` / 같음 | 1.0 |
| teleop_192753 | 297 | 1.000 | 1.000 | 0 / 0 | 1.000 (1.000) | `ab554aedfd93b7b9` / 같음 | 1.0 |

합계 5,953프레임. 모든 프레임에서 선·유효 마스크가 비트 단위로 같고 최종 지도 해시도 같다.
(합성 장면에서도 `test_roi_crop.py`가 전체화면 `bev_warp`+`blackhat_bev` 경로와 ROI 안이
비트 단위로 같음을 검사한다.)

## G2 — 시야가 줄지 않음

`fwd_v4_20261204T222546` 사용 구간 1,460프레임(2프레임마다)에서 유효 마스크 최대 거리
`view` 최소값 = **1.000 m**(양쪽 코드 모두). `view < 0.994 m`인 프레임 **0**. 참고로 언덕 삭제
전 코드(`hill_delete_v4/out/main_src`)는 같은 bag에서 시야가 0.45 m까지 줄었다
(`fig_view_series.png` 회색 점선, `fig_corner_map.png` 왼쪽).

## G3 — 처리 시간 (PC 1코어, `taskset -c 15`)

`PerceptionStage.process` 벽시계, 같은 bag·같은 프레임. ROI 잘라내기 전(HEAD)/후.

| bag | 프레임 | 평균 전→후 [ms] | p95 전→후 [ms] |
|---|---:|---:|---:|
| v4_221725 | 2142 | 7.92 → **7.49** | 11.06 → **9.76** |
| fwd_222546 | 1460 | 8.44 → **7.43** | 11.26 → **9.77** |
| rev_224028 | 1165 | 7.47 → **6.76** | 8.52 → **7.75** |
| fwd_230704 | 889 | 7.67 → **6.76** | 8.97 → **8.07** |
| teleop_192753 | 297 | 7.98 → 8.08 | 10.53 → **10.10** |

표의 teleop 행은 `taskset` 미적용으로 측정했다(로그 `run.log:2875,2878`). GATE 대상인 fwd_222546은 `taskset -c 15` 적용(로그 `run.log:2881,2884`)이다.

GATE의 G3 bag(`fwd_222546`)은 평균·p95 모두 감소 → 통과. teleop은 평균이 +0.10 ms(+1.3 %)
늘었고 p95는 줄었다(프레임 297개, 차이 0.1 ms 수준). 시야 1.0 m에서 ROI가 영상 행의
31–44 %만 남기 때문이다(아래). 시야 1.3 m 기본값(`rule.yaml`)에서는 잘라내는 행이 줄어
`official_real` 처리 시간이 1.23→1.27 ms(AB)로 사실상 같았다(G4 표).

## G4 — 회귀

- pytest: `PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test`
  → **214 passed, 6 skipped** (24.0 s).
- 기본 설정(`rule.yaml`) Isaac official_real 기록 영상, 2프레임마다:

| run | 프레임 | 마스크 SHA 전 / 후 | 조각 수 전/후 | 평균 ms 전/후 | p95 ms 전/후 |
|---|---:|---|---:|---:|---:|
| AB | 503 | `cae0e73ca581dec6` / 같음 | 2.107 / 2.107 | 1.23 / 1.27 | 1.64 / 1.72 |
| BA | 457 | `4d00da8c49023082` / 같음 | 1.672 / 1.672 | 1.12 / 1.22 | 1.31 / 1.49 |

마스크와 조각 수는 완전히 같다.
- 언덕 맵 회귀는 언덕 기능을 지웠으므로 대상 아님. 폐루프는 리드가 따로 잰다.

## ROI 여유 칸 16의 근거

`vision.ROI_MARGIN = 16`(BEV 칸 = 8 cm). ROI 밖에서도 남겨 두는 문맥 칸 수는 필터의 가장 큰
이웃 반경에서 정했다.

- 시야 가장자리 침식 `VIEW_ERODE 7` → 반경 3칸
- 블랙햇 닫기 원판 `rule.bh_kernel 9` → 반경 4칸 (더 큰 `bh_kernel2`면 최대 ~10칸)
- 판 배경 `medianBlur 11` → 반경 5칸, 판 가장자리 `rule.board_margin_cm 2.5` → 5칸
- 얇은표시 열기 `rule.thin_open 3` → 반경 1칸
- 자를 때 이중선형 샘플링 → 1–2칸

최대 10 + 2 = 12칸이면 되고, `bh_kernel2`·판 여백을 키워도 되도록 16칸을 둔다. 이 여유가
있어서 ROI 경계 행(전체 BEV 행 `cut=60`, 자른 배열 `r0=44`)의 필터 결과가 전체화면 경로와
같아진다.

## 실제로 바뀐 것

- `perception/stage.py`: 먼 띠를 `steady`(흔들림)일 때만 쓰던 마지막 시야 축소 경로 제거.
  `node.rocking`은 제어 속도 상한이 읽으므로 계속 계산하지만 시야·지도 쓰기에는 쓰지 않는다.
  시야는 항상 `min(LF_X_FAR, x_far_flat)` 하나.
- `vision.py`: `roi_view`/`bev_roi`/`roi_row0` 추가. `line_mask_blackhat`, `line_mask`,
  `reject_shaded`가 카메라 영상에서 ROI가 투영되는 행·열만 잘라(피치 보정 포함, 프레임마다
  계산) 호모그래피에 평행이동을 보정해 서브 BEV로 워프한다. 출력은 전체 BEV 배열에 다시
  붙여 `PerceptionOutput` 모양·좌표를 바꾸지 않는다.
- `perception/rule.py`: `thin_open`·`comp_filter`·`board_mask`를 ROI 서브 배열에서만 계산.
  판 영상도 `bev_roi`로 ROI만 워프.
- 시야 1.0 m에서 ROI는 영상 `640×480` 중 **`640×159`~`640×209` 행**(31–44 %)만 쓴다
  (열은 ±0.8 m가 화각보다 넓어 전체 폭). 예: 그린 프레임은 `640×159` = 102k px vs 307k px.
- 지운 키 정리: `experiments/isaac/params/*.yaml` 49개에서 언덕 전용 키를 지우고, 키가
  하나도 안 남은 언덕 전용 오버레이 10개를 삭제했다(`crest_*`, `deck_*`, `descent05*`,
  `elev_guard`, `hill_blackhat`). `config/*.yaml`과 launch에는 이미 0건이었다. 현재 상태
  문서(`PERCEPTION_HANDOFF.md` 7장, `PERCEPTION_STATUS.md` 1장, `prompts/perception.md`)를
  고쳤고, `VERSIONS.md`·리뷰·진행 보고서 같은 날짜가 박힌 역사 기록은 그대로 둔다(당시
  설정의 기록이며 지금 실행되는 설정이 아니다).

### 남은 키가 시작 오류를 내는지

이 PC에는 rclpy/ROS 2가 없다(`python -c "import rclpy"`
→ `ModuleNotFoundError`). 그래서 `ros2 launch`를 직접 돌려 확인하지는 못했다. launch는 yaml을
노드의 `parameter_overrides`로 넘기고, rclpy는 선언된 이름에 대해서만 override를 읽으므로
선언 안 된 키는 무시된다(오류 아님). 대신 `test_fixed_view.py`가 (1) 배포 config 5개에 지운
언덕 키가 0개, (2) 노드가 지운 키를 선언하지 않음, (3) 배포 config의 모든 키가 선언돼 있음
(오타·죽은 키가 조용히 무시되지 않도록)을 검사한다. **실제 launch 기동은 미확인**으로 둔다.

## 그림

- [`fig_view_series.png`](fig_view_series.png) — 4개 bag 시야 시계열, 기준(파랑)/바뀜(빨강
  점선). fwd_222546에는 언덕 삭제 전(회색 점선, 0.45 m)과 첫 코너 전 4.8 s 음영.
- [`fig_roi_area.png`](fig_roi_area.png) — 같은 프레임에서 전체 화면(ROI 밖 어둡게)과 실제로
  처리하는 ROI crop. 카메라 윗부분(사람)은 가렸다.
- [`fig_corner_map.png`](fig_corner_map.png) — fwd_222546 첫 코너(t=121.19 s) 지도,
  언덕 삭제 전(0.45 m) vs 후(1.0 m). 아래 띠에 첫 코너 전 4.8 s 시야.
- [`fig_time.png`](fig_time.png) — bag별 프레임당 인지 시간 평균·p95 전후 막대.

모두 512 KB 이하(`fig_roi_area.png` 220 KB가 가장 큼).

## 돌린 명령

`python` 은 rosbags·cv2 가 있는 실험용 환경이다.

```bash
# 기준 소스 스냅샷
mkdir -p experiments/hill_roi/tmp
git archive 0e1884da src/line_follower | tar -x -C experiments/hill_roi/tmp --one-top-level=main_src

# G1/G2/G3: bag별 마스크·지도·시간 덤프 (old = 기준, new = 이 코드)
PYTHONPATH=experiments/hill_roi/tmp/main_src/src/line_follower \
  python experiments/hill_roi/roi_dump.py \
  --label old --bags v4_20261204T221725 fwd_v4_20261204T222546 rev_v4_20261204T224028 \
  fwd_v4_20261204T230704 teleop_20261204T192753 \
  --preset src/line_follower/config/real_board_a.yaml --out experiments/hill_roi/out
# 같은 명령을 PYTHONPATH=src/line_follower, --label new 로 (G3는 앞에 `taskset -c 15 env`)

# 언덕 삭제 전 참고(그림): PYTHONPATH=experiments/hill_delete_v4/out/main_src/src/line_follower
#   ... --label prehill --bags fwd_v4_20261204T222546

# G1 비교표
PYTHONPATH=src/line_follower python \
  experiments/hill_roi/compare_roi.py --old experiments/hill_roi/out \
  --new experiments/hill_roi/out --out experiments/hill_roi/out/compare.json

# G4 official_real (기본 rule.yaml)
for lbl in old new; do
  PYTHONPATH=<old|new> python \
    experiments/hill_roi/official_roi.py --label $lbl --out experiments/hill_roi/out/official_$lbl.json
done

# 그림과 첫 코너 스냅샷
PYTHONPATH=src/line_follower python experiments/hill_roi/corner_snap.py --label new \
  --out experiments/hill_roi/out/snap_new.npz --preset src/line_follower/config/real_board_a.yaml
PYTHONPATH=experiments/hill_delete_v4/out/main_src/src/line_follower python \
  experiments/hill_roi/corner_snap.py --label prehill --out experiments/hill_roi/out/snap_prehill.npz \
  --preset src/line_follower/config/real_board_a.yaml
python experiments/hill_roi/make_figs.py

# 회귀
PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test
```

## 미확인 / 한계

- **ROS launch 미실행:** 이 PC에 rclpy/ROS 2가 없어 실제 노드 기동·파라미터 적용은 못 돌렸다.
  남은 키 무시 경로는 rclpy 동작에 근거해 적었고, 배포 config는 선언 키만 쓰는 시험을 넣었다.
- **G3 teleop 평균 +0.10 ms:** 지정 bag(fwd)은 통과. teleop은 평균이 소폭 늘고 p95가 줄었다.
- **G4 official_real 시간:** 시야가 1.3 m인 기본 설정에서는 잘라내는 행이 적어 처리 시간이
  사실상 같다(1.23→1.27 ms, 노이즈 수준). 마스크·조각 수는 동일.
- `fig_view_series`의 "전"은 이 가지 HEAD다. HEAD는 이미 언덕 삭제 뒤라 시야가 1.0 m로
  일정하다. 0.45 m 축소는 그 이전 코드(`hill_delete_v4/out/main_src`)를 회색 점선으로만 넣었다.
- 실차 bag·Jetson·외장하드는 읽기 전용으로만 읽었다. push 하지 않았다. 폐루프 완주율은
  재지 않았다(리드 담당).

## 검토 C2 반영 (C3, 2026-12-05)

런타임 코드(`src/line_follower/line_follower/`)는 건드리지 않았다. 문서·실험 도구만 정리했다.

| 항목 | 결과 |
|---|---|
| `PYTHONPATH=src/line_follower … -m pytest -q src/line_follower/test` | **214 passed, 6 skipped** (21.78 s) |
| `python -m py_compile` 고친 도구 4개 (`realtime_map_video.py`, `map_identity.py`, `deckfar_cpu_eval.py`, `deck_far_eval.py`) | 통과 |
| import 확인 | `realtime_map_video`, `deckfar_cpu_eval`, `deck_far_eval` import OK (`map_identity`는 `sys.argv`를 읽는 스크립트라 py_compile만) |
| 지적 1 (실행 확인) | `docs/REAL_ROBOT_SETUP.md` `x_far_slope` → `x_far_flat` |
| 지적 2 (시작 프롬프트) | `docs/prompts/perception.md`에서 `slope.py`·`terrain.py`·언덕 추적기 안내 제거, 시야 `x_far_flat` 하나 + `roi_view`/`bev_roi` ROI 잘라내기로 서술 |
| 지적 3 (현재 상태) | `docs/PERCEPTION_STATUS.md`의 `crest_guard`·`tipped`·`map_hill_elev`·`terrain` 서술을 "삭제됨(12-05, 오너 지시)"으로 |
| 지적 4 (구조 문서) | `ARCHITECTURE_SPEC.md`·`LAYERED_SPEC.md`에서 `terrain.py` 제거 |
| 지적 5 (삭제 키/모듈) | `realtime_map_video.py`(`map_hill_elev`), `map_identity.py`(`map_hill_elev`, `hill_line`), `deckfar_cpu_eval.py`(`map_deck_far_confirm`, `deck_far_crossline`), `deck_far_eval.py`(`map_hill_elev`, `perception.slope.deck_far_connected`) 참조 제거 |
| 지적 6 (언덕 전용 도구) | 후보 15개 중 12개 `git rm`. 3개는 남은 파일/테스트가 참조해 **삭제 보류·보고**: `hill_phase_eval.py`(→ `hillpack_failure_eval.py`, `hillpack_planner_ablation.py`, `test_hill_phase_eval.py`), `v10_hill_pathmap_eval.py`(→ `deckfar_cpu_eval.py`), `stage_bench.py`(→ `docs/JETSON_BENCH.md`) |
| 지적 7 (RESULT 크기) | `fig_roi_area.png` 296 KB → 220 KB |
| 지적 8 (G3 taskset) | teleop 행은 `taskset` 미적용 주석 추가 |

`git rm` 12개: `v4_offline.py`, `climb_view_oracle.py`, `descent_exit_replay.py`, `terrain_isaac.py`, `hill_transition_eval.py`, `descent_view_offline.py`, `terrain_offline.py`, `crest_camera_eval.py`, `hill_cpu_eval.py`, `hill_deck_replay.py`, `hill_miss_diag.py`, `hill_lookahead.py`.

C2_DONE

## 검토 C4 반영 (C5, 2026-12-05)

검토 C4의 "고치면 좋음" 네 묶음을 반영했다. 기본값·`competition.yaml`·`robot.yaml` 값,
판단·제어 코드는 건드리지 않았고 push·PR도 하지 않았다.

| 항목 | 결과 |
|---|---|
| (1) 깨진 언덕 도구 4개 | `hill_phase_eval.py`, `test_hill_phase_eval.py`, `hillpack_failure_eval.py`, `hillpack_planner_ablation.py` `git rm`. CI·`src/`·`*.sh` 참조 0 확인. `experiments/reports/perception.md`의 해당 5개 절에만 "도구는 2026-12-05 언덕 삭제로 제거됨" 한 줄 추가(역사 숫자는 그대로) |
| (1) `v10_hill_pathmap_eval.py` | `map_hill_elev` 키 2곳과 문서 문자열 2곳 제거. 확인 명령: `PYTHONPATH=src/line_follower:experiments/eval python -c "... LineMap(**CONDITIONS['V10_raw'])"` → 오류 없음 |
| (1) `deckfar_cpu_eval.py:125` | `map_opts = dict(v10.CONDITIONS['V10_raw'])`로 단순화 |
| (1) `stage_bench.py` | `terrain` import와 삭제된 단계 계측 4줄 제거. import OK, `--help` 정상(exit 0). 이 PC에 Isaac 기록이 없어 실제 `run_dir` 벤치는 **실행 안 함** |
| (1) `docs/JETSON_BENCH.md` | 안내 명령(`--frames`, `--params`, `hillview.yaml`)이 현재 도구와 일치 → 문서 수정 없음 |
| (2) 5-1 scaled ROI | `scale<1`이면 crop 원점을 `INTER_AREA` 축소 블록에 정렬(`u0/v0 -= % blk`). `SCALE=0.5 X_MAX=1.0`에서 선·유효 **비트 동일**(차이 0칸) |
| (2) 5-2 뒤쪽 지면 가드 | `_roi_box`의 네 모서리 `zc<=0`이면 전체 프레임 폴백. `LF_X_NEAR=0.10 X_MAX=1.0`에서 `roi_box=[0,640,0,480]`, 선·유효 **비트 동일** |
| (2) 시험 추가 | `src/line_follower/test/test_roi_crop.py`: (i) `near_scale 0.5`, (ii) `LF_X_NEAR 0.10`, (iii) dist·roll 보정 yaml(fx 499.60165, cx 318.08724, cy 250.93945, cam_h 0.1141, cam_x 0.080, pitch 0.018701, roll -0.006789)에서 ROI = 전체 warp. 환경변수는 기존 시험처럼 subprocess 새 import로 읽음 |
| (2) 기본 설정 불변 | 기본 env에서 `experiments/hill_roi/tmp/roi_check.py` 선·유효 **비트 동일** |
| (2) G1 지도 해시 5개 | `compare_roi.py` 재실행: `v4_221725 3b3842b3a7959a0d`, `fwd_222546 9dcab5873f6a4bab`, `rev_224028 7da1a39027cce977`, `fwd_230704 029d999e9b5cfa6f`, `teleop_192753 ab554aedfd93b7b9` — 5/5 **동일** |
| (2) G4 마스크 해시 | `official_roi.py` 재실행: AB `cae0e73ca581dec6`(503프레임, 조각 2.107), BA `4d00da8c49023082`(457프레임, 조각 1.672) — 2/2 **동일** (1회 실행) |
| (3) 시작 프롬프트 기본 버전 | `docs/prompts/perception.md:13` `V7-NearBlackhat640Wide` → `V10-NearBlackhat640HillPathMap` 계열 + 언덕 축소 삭제·path_map/언덕 키 기본 꺼짐 표기 |
| (4) 전체 시험 | `PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test` → **217 passed, 6 skipped** (22.98 s, 1회) |

**안 돌림:** Isaac 기록이 없어 `stage_bench.py` 실제 벤치, 폐루프 완주율, Jetson 실측은 돌리지 않았다.
G4 시간(AB 1.17 ms, BA 1.16 ms)은 1회 실행이라 부하 의존 = **미확인**. G1 해시는 저장된
`out/*.npz` 재계산이고 새 bag 덤프가 아니다.

## 공개 전 정리 (C6, 2026-12-05)

`git diff 1f80e3e5..HEAD`의 추가 줄에서 공개 저장소에 넣으면 안 되는 값을 찾아 고쳤다. 런타임
코드·설정·기본값은 바꾸지 않았고 push·PR도 하지 않았다.

| 항목 | 결과 |
|---|---|
| 홈 절대 경로 `…/miniforge3/envs/lf_b_dl/bin/python` (18줄) | `python`으로. 해당 문서·스크립트에 "`python` 은 rosbags·cv2 가 있는 실험용 환경"을 한 줄씩 명시: `hill_delete_v4/RESULT.md`, `replay_hill_delete.py`, `hill_off/RESULT.md`, `hill_off/review/REVIEW_H2.md`, `hill_roi/RESULT.md`, `hill_roi/REVIEW_C2.md` |
| 저장소 절대 경로 `…/26_robotprogramming_project/...` (2줄) | `<저장소 밖 bag 폴더>` 자리 표시로: `hill_roi/GATE.md:6`, `hill_roi/RESULT.md:6` |
| 메일 주소가 든 커밋 명령 | 내부 작업 지시문 2개를 `git rm`으로 추적에서 뺌: `experiments/hill_delete_v4/PROMPT.txt`, `experiments/hill_roi/PROMPT_REVIEW.txt`. 다른 추적 문서가 이들을 가리키는 곳 0(확인). 추적 안 된 `PROMPT_C3~C6.txt`·`PROMPT.txt`는 건드리지 않음 |
| 파이썬 코드 기본 인자 | 절대 경로 없음(변경 없음). `replay_hill_delete.py` 독스트링 예시 1줄만 `python`으로 |
| 미디어 경로, IP 주소, 호스트 이름 | 추가 줄에 0 |
| 그림 `fig_view_series.png` | 회색 점선 범례에 "before hill deletion (main V4)" 추가, `out/*.npz`로 재생성. 80,520 bytes(≤ 512 KB), PNG 메타데이터 없음 |
| 재검색 | 같은 검색(추가 줄의 홈 절대 경로·미디어 경로·메일·IP·호스트 이름) 결과 **0**, 남긴 것 0 |
| pytest | `PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test` → **217 passed, 6 skipped** (24.19 s) |
| py_compile | `experiments/hill_delete_v4/replay_hill_delete.py`, `experiments/hill_roi/make_figs.py` 통과 |

고친 줄 22(경로 20 + 메일 2), 남긴 것 0.
