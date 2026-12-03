# 인지 파트 현재 상태와 다음 할 일 (2026-11-30 기준)

리드 세션(Claude)이 오토 컴팩트 전에 남기는 인수인계 문서다. 숫자의 근거와 표는 `docs/VERSIONS.md`에 있고, 여기는 요약과 할 일이다.

## 1. 기본값과 설정

- **인지 기본값: V10-NearBlackhat640HillPathMap** (`config/rule.yaml`, `robot.yaml`). 블랙햇 선 판정, 넓은 시야 0.31–1.3 m × ±0.8 m, 근거리 우선 + 먼 선 3프레임 확인, 경사로 꼭대기 보호(`crest_guard`), **IMU 고도 언덕 선 보호(`map_hill_elev: true`)**, **정제 지도 + 5노드 `path_map_node` (`map_path_map: true`, `map_planning_layer: path`, `use_path_map_node: true`)**.
- **실물 전용 설정 (`robot.yaml`에만 켬, 시뮬 `rule.yaml`은 끔):**
  - `rest_pitch_auto: true` — 출발 전 정지 동안 IMU 정지 피치·가속도 잔차 측정
  - `rest_pitch_track_m: 1.0` — 평지 주행 중 피치를 기준선으로 따라감(사용자 아이디어)
  - `elev_deadband_deg: 1.5`, `elev_reset_after_m: 0.3` — 평지에서 고도 안 쌓음, 내리막 뒤 평지 복귀
  - `imu_slip_max_s: 0.5` — 0.5 s 넘는 "미끄러짐"은 IMU 표류로 보고 바퀴를 믿음
  - `camera_pitch_source: lowpass` — 평지 카메라 피치를 거른 IMU 피치로(강한 잡음 0/8 → 8/8)
  - R3 20 s는 `robot.launch`의 `start_after`(20)가 지킴: 단일 노드는 `start_hold_s`를 launch가 강제(yaml 무관), 4노드는 판단·제어를 20 s에 띄움. 인지·지도는 `start_delay` 2 s에 떠서 정지 피치 측정. **판단·제어 팀에 알릴 것**(공용 launch 변경)
  - `pose_sync_imu: true`(첫날은 `real_day1_nosync.yaml`로 끔), Fast DDS 공유 메모리 프로필 자동(`config/fastdds_shm.xml`)
- **옵션(기본 꺼짐):** `map_edge_guard`, `map_miss_confirm`, `rule.thick_cut_m`, `rule.shade_ratio`, `rule.bh_kernel2`, `hill_blackhat`, `map_near_erase`, `rule.thin_open`(타일 이음매, 첫날 사진에서 틈이 보이면 3), `map_far_miss_keep`(먼 놓침이 선을 못 지움, V9 후보 169).
- Isaac 오버레이: `experiments/isaac/params/` — `v7_map.yaml`, `v8_map.yaml`, `real_pose_guard.yaml`(실물 설정 묶음, 시뮬용 hold 3 s), `real_day1_nosync.yaml`, `calib_*.yaml`.

## 2. 오늘까지 확인한 것 (요약)

| 항목 | 결과 |
|---|---|
| V8 지도 | 검증 맵(무작위 조명) 0.984/0.983, 불규칙 맵 0.993/0.997, 언덕 구간 재현율 0.98–1.00 |
| 폐루프 | 공식 단일 13/13, 4노드 35/38(V7 15/15, p 0.55), split_v8c 13.9/14 |
| 피치 1° 오차 | 정밀도 0.41(V7)/0.70(V8), 폐루프 0/10 → `selfcal`로 0/10 → 10/10 |
| `selfcal` | 피치·roll 자동 보정. 처음 보는 조건(불규칙 맵, 피치+0.7°·roll−0.6° 동시) 20/20 0.08° 안 |
| roll 1° | V8 0.93/0.88. 첫날 허용 0.3° |
| 카메라 높이 | +1 cm → 0.59. `selfcal`이 피치와 구별 못 함 → `mount`+자로 ±2–3 mm |
| 선 폭 2–5 cm | 견딤 |
| 속도 0.5 m/s, 프레임 10 Hz | 견딤(Isaac은 번짐 없음, 실물 노출 짧게) |
| 강한 줄무늬 그림자 | 약점: 정밀도 0.46, 폐루프 0/10 |
| 영상 지연 자동 추정 | 실패(최대 20 ms 틀림) → 회전 bag으로 측정 |
| 첫 직각 코너 맴돌기 | 원인 = 맴돌기 시작 순간 지도의 10–11 cm 틈(멀리 시야 가장자리에서만 본 선이 가장자리 놓침에 지워짐). `map_edge_guard`가 메우나 정밀도 −0.02, 기본 꺼짐 |
| Jetson 4노드 | 인지 p95 10–12 ms, 지도 11–14 ms, DDS 수정으로 영상 68 % → 100 % |

## 3. 센서 잡음 시험 (Isaac `ISAAC_NOISE`, 2026-11-28 오후)

`experiments/isaac/drive_core.py`의 `ISAAC_NOISE="odom_scale=..,imu_pitch_bias_deg=..,imu_pitch_std_deg=..,imu_yaw_drift_deg_s=..,gyro_std=..,seed=.."`. 맵 `corner4_hill`.

- 발견한 실물 버그 2개(둘 다 고침, 합성 시험 있음, `test_pose_reference.py`):
  1. 고도 적분이 평지에서 되돌지 않아 언덕 상태에 갇힘 → 시야 0.45 m. (고도 데드밴드·내리막 뒤 초기화·기준선 추적)
  2. IMU 피치 바이어스 때문에 `imu_slip`이 꼭대기마다 미끄러짐으로 오판 → **이동 거리가 4 s 넘게 멈춤** → 지도·검출 붕괴. (가속도 잔차 보정, 미끄러짐 시간 제한, 노드 안 출발 대기)
- 실물 수준 잡음(odom +1.5 %, 바이어스 0.3°, 흔들림 0.1°, 표류 0.015°/s): A(보완 없음) 5/5, B(보완 전부) 4/5 — B 실패 1회는 IMU와 무관한 코너 틈 맴돌기(`noise_ab/B_03`, 6.45 m). 차이 없음.
- 강한 잡음(odom +3 %, 바이어스 0.5°, 흔들림 0.3°): A 0/2, B(원시 IMU 피치) 0/8, **B + `camera_pitch_source: lowpass` 8/8**(p ≈ 0.0002). 잡음 없을 때 lowpass 횡오차 +0.1 cm라 실물 설정에만 켬.

## 3-1. 바이어스 재시험 (2026-11-29)

보정을 맞춘 IMU 바이어스 −0.3°/+0.8°, `corner4_hill`: A(시뮬 기본) 2/10, B(실물 설정) 9/10, p = 0.0055 — 실물 옵션 유지 근거. `easy_9009`는 잡음 없이도 머리핀 출구 사각지대로 0/3(판단 팀 전달 사항). 경사로 옆면 거짓 선은 거짓 칸의 6.8 %뿐(안 고침). 남은 거짓 칸 대부분은 매트 가장자리 선 — `rule.bh_edge_fill` 시도는 효과 적어 채택 안 함. 실물 매트 가장자리 사진 필요.

## 3-2. 비판적 점검 (2026-11-29 오후)

- **타일 이음매**(시뮬에 없던 위험): 2 mm·어두움 0.6 이음매에서 V8 프레임 정밀도 0.994 → 0.726, 4 mm 0.472(강한 그림자급). 옵션 `rule.thin_open 3`이 0.994/0.970으로 되돌림, 대가 최종 지도 재현율 −0.007. 기본 꺼짐, 첫날 사진으로 결정(`VERSIONS.md` "타일 이음매").
- **재방문 이중 선 — 정정**: 오전 수치(+2 % 29.5 %, +1 % 18 %)는 `revisit_eval.py`의 시험 지점 선택 결함(사전순 점 목록의 번호 차이를 선 위 거리로 씀) 때문이었다. 고친 도구로 공식 트랙 4노드 폐루프 20회(1660점) V8 이중 선 +1 % 0.2 %, +2 % 0.7 %; 불규칙 맵(1334점) +1 % 7.1 %(V7 1.6 %). 남는 경우는 두 통과 모두 선을 옆에서만 본 자리. 여유 `map_near_margin` 20은 이중 선을 절반으로 줄이나 기본 지도 0.984/0.983 → 0.974/0.977 → V8 유지. 첫날 자이로 배율 기준 2 %. 판단 팀 전달 항목에서 '재방문 이중 선'은 '공식 트랙에서는 무시해도 됨'으로 낮춤.
- 영상 잡음 σ 15·번짐·감마·JPEG에는 V8이 이미 강함(정밀도 ≥ 0.992) — 더 볼 필요 없음.
- 리뷰 09:00 지적 처리: P14 `day1_check` 띠 판정이 가로 선을 띠로 오인(6–20행 선 → 1.8–5.7 %) → 이상치 행을 빼는 사인 맞춤으로 고침(0.0 %, 띠 5 %는 그대로 5.0 %). P11 정지 표본 기준을 노드·스크립트 모두 `0.8 × 18 s × IMU Hz ≥ 200`으로 통일. P5 정지 std는 기록만, `hybrid` 재검토는 2.2 직진 bag으로. P4 강한 잡음 비교에 "보정 없음" 단서. P12 준비물에 체커보드.

- **먼 시야 재현율(새 지표 `range_offline.py`)**: 예전 오프라인 시험은 정답이 0.85 m까지뿐이었다. 넓은 시야 정답으로 재니 1.05–1.3 m 재현율 0.615, 가로지르는 선 0.309(영상에 대비가 거의 없음, 문턱 낮추기는 정밀도만 깎음). 판단 팀 전달: 먼 구간 무검출을 '길 없음'으로 쓰지 말 것.
- **`map_far_miss_keep 169`(옵션, 기본 꺼짐)**: 먼 놓침이 선을 못 지움 → 공식 트랙 결정 순간 틈 4.04 % → 3.47 %, 늘어난 거짓 칸은 경로 0.5 m 밖. V9 후보(첫날 뒤 폐루프 약 60회로 결정).

- **`crest_guard`(옵션, 기본 꺼짐)**: 경사로 꼭대기에서 몸체가 이미 기운 프레임을 경사로 시야로 → tiles60 30맵 짝 비교 V8 14/30 → 25/30(p = 0.0034). 기본값 후보 1순위(팀 결정).
- **`map_far_miss_keep 169` 폐루프**: `crest_guard` 위에서 50/60 대 51/60, 차이 없음 → 기본값에 넣지 않음.
- **먼 시야 재현율 올리기**(합성 재현): 초점이 가장 민감(번짐 0.3 px 0.96, 0.7 px 0.61), 카메라 15 cm·6° 숙임이면 0.92(사각지대 0.33 m 유지), 1280 해상도는 효과 작음, 소프트웨어 선명화는 잡음에서 정밀도 0.35라 안 됨. 첫날 초점 확인 추가.

## 3-3. V10 언덕 선 보호 · 정제 지도(path_map_node) · 병렬 검증 (2026-11-30)

- **코드 수정**: `stage.py` `level_pitch()` 실물 정지 피치 오프셋 반영 및 `tipped(..., deck_deg=deck_crest_deg)`(`1.0°` 시뮬 / `1.2°` 실물) 평대 이탈 보호, 언덕 `terrain.line_mask_profile` 모양 필터 및 `VIEW_ERODE` 일관 적용, 미사용 BGR 왜곡보정 생략, `line_map.py` `map_hill_elev`(언덕/정상 선 보호 + 평지 경사로 옆 0.26–0.37 m 오검출 소급 제거 + 평대 `cobs >= 195` 승격 · 먼 선 2프레임 확인 · 연속 2프레임 미관측 시에만 삭제), `path_map.py` `scipy` 제거 + `clean(raw)` 전체 재현율 보존 + `near_prio` 바닥 다리 차단, `split/path_map_node.py` 5노드 분리.
- **60회 24코어 CPU 로그 재현 (`experiments/eval/v10_hill_pathmap_eval.py`)**: `crest_tiles`(30회) 정밀도 `0.9786→0.9795`, 거짓 칸 `6508→6331`, 전체 재현율 `0.9268→0.9345`, 경사로 재현율 `0.8661→0.8757`, `gap>9cm` `11.9%→8.7%`; `coverage_val`(10회) 경사로 재현율 `0.9947→0.9993`, 전체 재현율 `0.9835→0.9870`, `gap>9cm` `5.8%→5.5%`; `split_v8c`(20회) 정밀도 `0.9659`, 재현율 `1.0000`, `gap>9cm` `3.7%→3.6%`.
- **RTX 3090 GPU Isaac Sim 직결 (`experiments/isaac/direct_follower_client.py --split`)**: 데크 보호 뒤 `tile_014` 데크 앞길 RED `58→5 cm` (`54.10 s` 완주), `tile_036` 데크 앞길 RED `59→0 cm` (`FP 272→194`), `tile_005` `45.80 s` (`RED 0, FP 0`), `tile_058` `46.97 s` (`RED 8`), `official` **65.03 s** 완주 (S1 `0.23`, S2 `0.21 cm`, `13.0/14` ≤ 2 cm).
- **판단 파트 전달 메모**: `planning/rule.py:30-37` `RulePlanner.prune()`에서 `lock[:-1] + pts`가 동일 연속 좌표를 만들 때 `ux=uy=0` (`0 <= 0`)으로 경로가 영구 동결됨(`tile_036` `8.86 m` 정지 원인). `tile_029` `4.62 m`는 데크 선 보완으로 코너 진입 속도가 빨라지며 U턴 출구 사각지대에 들어간 사례(권한 경계상 인지 파트 미수정).
- **Gazebo 배속·병렬 런너**: `launch/{line_follower,split}.launch.py` `rtf:=...` (`fast_world_sdf`) + `experiments/eval/run_gazebo_parallel.sh` 추가 (실 Gazebo 기동은 호스트 docker 소켓 권한 제한으로 미실행).
- **제어 파트 전달 메모**: `control/rule.py:53`의 `v_hill` 판정은 `abs(node.pitch_f)`를 직접 쓰므로 실물 정지 피치 오프셋(`rest_pitch`) 반영 검토 필요(권한 경계상 인지 파트에서는 미수정).

## 4. 다음 할 일 (우선순위)

1. ~~평지 카메라 피치를 거른 값으로~~ 완료(`camera_pitch_source: lowpass`, 실물 설정). 원인은 경사로 바로 뒤 코너(2–4 m). `hybrid` 두 변형 시도: 자이로 조건판은 깨끗할 때 0.64 cm로 되돌리나 강한 잡음 4/8 → 채택 안 함, `lowpass` 유지. 첫날 정지 피치 표준편차 < 0.1°면 다시 볼 것.
2. ~~코너 틈 폐루프 평가~~ 완료(`experiments/eval/closed_loop_gaps.py`): 9 cm 넘는 틈 프레임 V8 4.03 %, 가장자리 보호 3.88 % — 대부분 구조적(출발·언덕·코너 너머), 기본값 안 넣음. 판단 팀에 틈 연결 한도 9 → 12 cm 요청은 여전히 유효.
3. ~~cm 오프셋 지표~~ 완료(`experiments/eval/map_offset_eval.py`): 기준 평균 0.61 cm(바닥 ≈ 선 폭), 피치 +1°에서 0.95 cm·p95 2.5 cm.
4. ~~odom 드리프트에서 V8 점검~~ 완료(`experiments/eval/odom_drift_eval.py`): 모든 드리프트 조건에서 V8 ≥ V7. 재방문 이중 선 지표도 완료(`revisit_eval.py`, 오후 정정): 공식 트랙 +2 %에서 V8 0.7 %. 실물 첫날 자이로 배율 측정(제자리 360° 회전, 기준 2 %).
5. ~~IMU 주기 독립~~ 완료(리뷰 P3): 필터·적분 문턱 시간 기반, 30 Hz에서 옛 값과 같음.
6. 실물 첫날 — 먼저 `experiments/jetson/day1_check.py`(센서 주기·정지 IMU·밝기·띠 한 번에 판정): 카메라 재장착·OpenCR(사람), `mount`(`--body-pitch-deg`), `selfcal`, `image_delay` 회전 bag, 노출 8.33 ms 고정(2026-11-29 정리: 번짐 무해, 짧은 노출은 LED 깜빡임 띠에 약함), 실제 코스 사진·선 폭·매트 색.

## 5. 작업 규칙과 환경 (세션이 바뀌어도 지킬 것)

- 한국어로만 답한다. push는 사용자가 명시적으로 승인할 때만(`ALLOW_PUSH=1 git push origin dev/two-track:wlsgur0317/two-track`). **사용자가 "PR 말고"라고 함 → 지금은 올리지 않음.** 원격보다 로컬 커밋 100개 앞섬(11-29 오후). push 전 CI 5단계(`/tmp/ci_run.sh`를 컨테이너 `line_follower_lab`의 `/tmp/ci_ws`에서; 마지막 green은 HEAD `572edbc`(2026-11-29 오후) 5단계 모두 통과, 274 tests).
- 커밋: `git -c user.name=wlsgur0317 -c user.email=wlsgur0317@chungbuk.ac.kr commit`, 끝에 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. `--no-verify` 금지.
- 판단용 로그 100개는 **사용자가 시킬 때만**. 다른 파트 코드(planning/control) 수정 금지, 알릴 내용만 정리.
- Isaac: 레인 2개까지. 레인 1 = 포트 18993 / 도메인 107, 레인 2 = 18996 / 109. 장기 작업은 `/home/rvlab/bin/lfrun <unit> 8G <repo> "<cmd>"`(systemd). 배치는 `run_isaac_drive.sh`의 frozen 복사본으로. 설정은 시작 로그 `settings:` 줄로 확인(R7 함정).
- 재생 평가 스크립트를 결과 폴더로 복사할 때는 `root=` 줄을 절대 경로로 바꾼다(아니면 경로 버그로 전부 실패).
- 오프라인 평가 스크립트(스크래치): 최종 지도 규칙 비교 `rules_cmp.py`, 앞길 재현율 `ahead_cov.py`, 피치/roll 표 `pitch_cmp.py`, 맴돌기 시작 지도 `spin_snap.py` — 스크래치패드는 지워질 수 있으니 필요하면 `experiments/eval/`로 옮길 것(Opus 지적: 앞길 지표 스크립트가 저장소에 없음).
- 리뷰: 6시간마다 `docs/reviews/REVIEW_*.md`(03/09/15/21시). 리뷰 2100 읽음(남은 지적: R3 대기가 노드 안으로 옮겨짐 P1, 잡음 A/B 교란 P2 — 바이어스가 기본 정지 피치 0.33°와 상쇄).
- DeepSeek(opencode): 긴 지시는 저장소 안 임시 파일로 주고 "그 파일을 읽고 수행"이라고 해야 동작함(명령줄 인자로 길게 주면 아무것도 안 함). 결과는 반드시 검증.
