# 언덕(경사) 처리 제거 — 결과 (H1, 2026-12-04)

브랜치 `p/remove-hill-20261204`, 기준 `main e8e51267`(인지 V4). 오너 지시: 실제 경기장에
언덕이 없으므로 인지·지도에서 언덕 때문에 넣은 처리를 모두 뺀다. 순서: 목록 → 한 스위치 →
확인 → 삭제.

## 1단계. 목록

[`HILL_INVENTORY.md`](HILL_INVENTORY.md) — 인지·지도의 언덕 처리 전체 표. 각 항목을
`[H] 언덕 전용`, `[I] IMU 피치·롤 투영 보정`, `[F] 평지 공용`으로 분류. 판단·제어가 읽는
곳(`control/rule.py:53`의 `pitch_f`/`v_hill`, split 전선)은 별도 표(삭제하지 않음).

커밋 `26b2da62 [T-우리] Inventory hill-only perception and map handling`.

## 2단계. 한 스위치 `hill_off`

- `node_core.declare_follower_parameters`에만 선언(기본 false, `rule.yaml`에는 넣지 않음).
- `hill_off=true`: `slope_state='flat'`, `elev=0`, 시야 `x_far_flat`, 크레스트·경사·deck·
  climbslip·terrain·hill_memory·hill map 층을 모두 건너뛴다. `hill_off=false`는 기존과 비트 동일.
- `hill_off_imu_proj`(기본 true): `hill_off`일 때 IMU 피치/롤 투영 보정 유지.
  false면 고정 장착 피치(`REST_PITCH + MOUNT_PITCH`).
- 시험: `PYTHONPATH=src/line_follower python3 -m pytest -q src/line_follower/test`
  → **248 passed, 6 skipped**. 새 시험 `test_hill_off.py`:
  파라미터 없음 == 명시적 false, `hill_off=true` 평지 경로, IMU 스위치, 그리고
  `git archive e8e51267` 대비 비트 동일(스테이지 지도/관측 해시) 시험.

커밋 `3fdc9a40 [P] Add hill_off switch ...`.

명령(오프라인 재생):

`python` 은 rosbags·cv2 가 있는 실험용 환경이다.

```bash
PYTHONPATH=src/line_follower:experiments \
  LF_CAMERA_CALIB=experiments/hill_off/in/calib_c.yaml LF_X_NEAR=0.350 \
  taskset -c 0-7 nice -n 10 python \
  experiments/hill_off/replay_bags.py --out experiments/hill_off/out
```

## 3단계. 실물 bag 판별 (오프라인)

대상(읽기 전용, `experiments/hill_off/in/bags/`): `20261204T091531_61cbb0d3`(34 s),
`20261204T102336_f3d4fa4d`(앞 20 s), `cam_20261204T182612`(앞 15 s),
`teleop_20261204T192753`(앞 20 s). bag 프레임을 3–7개마다(≈4 Hz) 샘플링해 `/odom`·`/imu`를
실제 `PoseEstimator`에 넣고, 실제 `PerceptionStage`를 돌렸다. 설정은 `robot.yaml`
(실물 기본값). 세 조건: 기본 / hill_off+IMU / hill_off noIMU.

### (a) 기본값에서 언덕 처리가 켜진 비율

네 bag 모두 **언덕 상태 프레임 0** (`flat`만), 시야 축소 0, 최대 |IMU 피치| 0.54–1.75°로
`steady_pitch_deg=3°` 미만. 즉 지금 기본값의 언덕 처리는 실물 평지 주행에서 한 번도
작동하지 않았다(지도 고정·투영 무효·시야 축소 없음). 장면 그림은 각 bag 그림의 위쪽
IMU 피치 시계열(빨간 점선 = ±3°)과 가운데 카메라/BEV(최대 |피치| 프레임)에 표시했다.

### (b) 세 조건 비교 (선 실제 2 cm)

| bag | 조건 | 프레임 | hill-active | 선 폭 중앙값 [cm] | 지도 선 칸 | 고립 조각 | 선 폭 [cm] | 처리 ms (평균/p95) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 091531 | 기본 | 153 | 0 | 2.00 | 6854 | 289 | 2.00 | 3.39 / 5.05 |
| 091531 | hill_off+IMU | 153 | 0 | 2.00 | 6854 | 289 | 2.00 | 2.76 / 3.99 |
| 091531 | hill_off noIMU | 153 | 0 | 2.00 | 6786 | 304 | 2.20 | 2.87 / 3.96 |
| 102336 (20 s) | 기본 | 81 | 0 | 2.00 | 4918 | 124 | 2.20 | 2.87 / 4.16 |
| 102336 (20 s) | hill_off+IMU | 81 | 0 | 2.00 | 4918 | 124 | 2.20 | 3.12 / 7.50 |
| 102336 (20 s) | hill_off noIMU | 81 | 0 | 2.00 | 4818 | 117 | 2.20 | 2.69 / 3.81 |
| cam_182612 (15 s) | 기본 | 62 | 0 | 2.00 | 1080 | 34 | 2.10 | 2.38 / 3.05 |
| cam_182612 (15 s) | hill_off+IMU | 62 | 0 | 2.00 | 1080 | 34 | 2.10 | 2.97 / 2.65 |
| cam_182612 (15 s) | hill_off noIMU | 62 | 0 | 2.00 | 1163 | 44 | 2.20 | 2.26 / 2.72 |
| teleop_192753 (20 s) | 기본 | 85 | 0 | 2.00 | 1177 | 37 | 2.00 | 2.78 / 3.80 |
| teleop_192753 (20 s) | hill_off+IMU | 85 | 0 | 2.00 | 1177 | 37 | 2.00 | 2.58 / 3.65 |
| teleop_192753 (20 s) | hill_off noIMU | 85 | 0 | 2.00 | 1211 | 30 | 2.20 | 2.54 / 3.59 |

- **기본 == hill_off+IMU**: 네 bag 모두 지도 선 칸·고립·선 폭이 완전히 같다(언덕 프레임 0).
- **hill_off noIMU**: 지도가 조금 달라진다(칸 수 −68 ~ +83, 선 폭 2.0→2.2 cm). 평지에서도
  IMU 투영 보정이 지도에 영향을 준다는 뜻 → `hill_off_imu_proj` 기본 true 유지 근거.
- 선 BEV 폭은 세 조건 모두 실제 2 cm와 일치(중앙값 2.00 cm).

그림: bag별 그림 4장(`figs/fig_bag_*.png`, 각 `_small.jpg`)은 실차 카메라 화면이 그대로 들어 있어(위쪽을 가리지 않았고 두 장에는 사람이 찍힘) 공개 가지에서 뺐다. 수치 원본 [`figs/summary_all.json`](figs/summary_all.json)은 그대로다. `replay_bags.py`로 그림을 다시 만들면 카메라 칸이 가려지지 않으니 그대로 올리지 않는다.

## 4단계. official_real 재생

`V4_official_real_{AB,BA}_r101`의 `camera.mp4`(30 Hz)를 `perception_log`의 프레임별
pose·카메라 피치·IMU 피치·elev로 재생하고, 실제 `PerceptionStage` + rule planner를 돌렸다.
설정은 `rule.yaml`(시뮬 기본값). 기록된 런도 `slope=flat`, `elev=0`이었다.

| run | 조건 | 프레임 | hill-active | 선 [cm] | 지도 칸 | 고립 | 선 폭 [cm] | 경로 길이 평균 [m] | 처리 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| AB | 기본 | 1006 | 0 | 2.5 | 12360 | 1 | 3.0 | 0.490 | 2.50 |
| AB | hill_off+IMU | 1006 | 0 | 2.5 | 12360 | 1 | 3.0 | 0.490 | 2.43 |
| AB | hill_off noIMU | 1006 | 0 | 2.5 | 12861 | 2 | 3.0 | 0.480 | 2.45 |
| BA | 기본 | 914 | 0 | 2.5 | 8942 | 4 | 3.0 | 0.234 | 2.84 |
| BA | hill_off+IMU | 914 | 0 | 2.5 | 8942 | 4 | 3.0 | 0.234 | 2.88 |
| BA | hill_off noIMU | 914 | 0 | 2.5 | 9102 | 4 | 3.0 | 0.458 | 2.85 |

- **기본 == hill_off+IMU** (지도·경로 해시 동일). noIMU만 지도 칸 수와 경로 길이가 달라짐.
- 두 런 모두 7.76 m / 6.72 m에서 이탈한 기록(`result.json`)이라 종점 경로는 0인 프레임이
  많았고, 평균 경로 길이로 비교했다.

그림: [`figs/fig_official_AB.png`](figs/fig_official_AB.png),
[`figs/fig_official_BA.png`](figs/fig_official_BA.png) (+ `_small.jpg`). 원본
[`figs/summary_official_all.json`](figs/summary_official_all.json).

## 5단계. 언덕 전용 코드 삭제

되돌리기 쉽게 기능별로 나눠 삭제했다.

| 커밋 | 삭제 내용 |
|---|---|
| `c502383a [P]` | 언덕 보정 인지 플러그인 `perception/rule_hill.py`, `perception/rule_plane.py`와 `config/rule_hill.yaml`, `config/rule_plane.yaml` |
| `0ff22a50 [P]` | `terrain.py`, `perception/slope.py`(SlopeTracker/HillMemory/크레스트 기하), `stage.py`의 경사 상태기·지형 투영·크레스트 가드·오르막/내리막/deck 시야·imu_floor·hill_memory·slope_y_half, `line_map.py`의 hill-line 보호·deck far 확인·램프 옆면 정리. 언덕 시험(`test_slope_tracker`, `test_deck_far`, `test_hill_elev_map`, `test_hill_off`) 삭제 및 나머지 시험 조정 |
| `568521db [P]` | `node_core.py`의 고도 적분·바퀴 미끄러짐(imu_slip/climb_slip)·elev_deadband/elev_reset, 언덕 전용 파라미터 선언, 그리고 `rule.yaml`/`robot.yaml`의 해당 키 |

삭제 후:
- `PYTHONPATH=src/line_follower python3 -m pytest -q src/line_follower/test` → **203 passed, 6 skipped**.
- 삭제 후 재생 결과 = 삭제 전 `hill_off+IMU`와 **정확히 동일**.

| 대상 | 삭제 전 hill_off+IMU | 삭제 후 | 일치 |
|---|---|---|---|
| bag 091531 | 칸 6854 · 고립 289 · 폭 2.00 cm · 선 2.00 cm | 6854 · 289 · 2.00 · 2.00 | 예 |
| bag 102336 | 4918 · 124 · 2.20 · 2.00 | 4918 · 124 · 2.20 · 2.00 | 예 |
| bag cam_182612 | 1080 · 34 · 2.10 · 2.00 | 1080 · 34 · 2.10 · 2.00 | 예 |
| bag teleop_192753 | 1177 · 37 · 2.00 · 2.00 | 1177 · 37 · 2.00 · 2.00 | 예 |
| official AB | 12360 · 1 · 3.0 cm · 평균 경로 0.4901 m | 12360 · 1 · 3.0 · 0.4901 | 예 |
| official BA | 8942 · 4 · 3.0 cm · 평균 경로 0.2340 m | 8942 · 4 · 3.0 · 0.2340 | 예 |

남긴 것(삭제하지 않음): 판단(`planning/`)·제어(`control/`) 코드와 `v_hill`(제어 속도 상한),
지도 `frozen`/`restored` 층, IMU 피치·롤 투영 보정(`pitch_at`, `rest_pitch_auto`,
`rest_pitch_track_m`, `camera_pitch_source`, 카메라 마운트 피치/롤). `map_noline`/관측 출처의
선택적 슬롯은 호출자가 넘긴 slope 라벨을 계속 기록하지만, 인지 단계는 항상 `flat`을 넘긴다.

## 요약 (5줄)

1. 언덕 처리 전체를 `[H] 언덕 전용` / `[I] IMU 투영 보정` / `[F] 평지 공용`으로 목록화했고, 실물 4 bag에서 언덕 상태는 **0프레임**이었다.
2. `hill_off` 한 스위치(기본 false, 비트 동일)와 `hill_off_imu_proj`를 넣어 확인한 뒤, 기능별 3개 커밋으로 언덕 전용 코드를 삭제했다.
3. 실물 bag에서 기본 == `hill_off+IMU`(지도 완전 동일), `noIMU`만 지도가 달라져 IMU 투영 보정은 유지 가치가 있음을 확인했다.
4. official_real(AB/BA)에서도 기본 == `hill_off+IMU`, 삭제 후 결과가 삭제 전 `hill_off+IMU`와 수치·경로까지 동일했다.
5. 최종 pytest 203 passed / 6 skipped, 지도 `frozen`/`restored`·판단·제어·IMU 투영 보정은 보존했다.

H1_DONE
