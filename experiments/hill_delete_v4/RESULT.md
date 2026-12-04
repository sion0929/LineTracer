# 언덕 알고리즘 삭제 전후 — 실차 bag 재생 (검증 C)

브랜치 `p/remove-hill-v4-20261205` = main V4 `1f80e3e5` + 언덕 알고리즘 삭제.
삭제 전 코드는 `git archive 1f80e3e5 src/line_follower`를 `out/main_src`에 풀어 썼고,
조건이 어느 파라미터/상태 때문에 켜졌는지 프레임별로 남기려고 `stage.py`에
`node.view_debug`(x_far와 reasons)만 추가했다. 계산 경로는 바꾸지 않았다.
설정: `config/real_board_a.yaml`, `calib_real_1204.yaml`, `LF_X_NEAR=0.350`, `robot.yaml` 위에 덮음.

**한 줄 결론:** 삭제 전 코드는 V4 bag 4개 중 3개에서 시야를 줄였고, 특히
`fwd_v4_20261204T222546`은 2920프레임 중 2841프레임(97.3 %, 98.32 s)을 0.45 m로 줄인 채
첫 코너(121.2 s)까지 갔다. 시야가 줄지 않은 프레임의 마스크 해시는 삭제 전후 **100 % 동일**했다.

## 1. 삭제 전후 (preset A, bag 카메라 2프레임마다 = 약 15 Hz)

`view`는 `obs.valid`가 있는 가장 먼 BEV 행의 거리다. 삭제 전 `x_flat=1.0 m`보다 6 cm 이상
가까우면 "시야 줄어든 프레임"으로 셌다. `프레임`은 샘플 수다.

| bag | 프레임 | 삭제 전 시야 축소 | slope 상태(삭제 전, ≠flat) | view 중앙값 전/후 [m] | 지도 선 칸 전/후 | 성분 수 전/후 | 고립 조각 전/후 | 프레임당 조각 전/후 |
|---|---:|---:|---|---:|---:|---:|---:|---:|
| v4_221725 | 2142 | 105 (4.9 %) | descent 68 | 1.00 / 1.00 | 7780 / 7376 | 128 / 112 | 74 / 59 | 1.65 / 1.70 |
| fwd_222546 | 1460 | 1421 (97.3 %) | climb 56 | 0.45 / 1.00 | 3573 / 8622 | 44 / 196 | 17 / 119 | 0.49 / 1.14 |
| rev_224028 | 1165 | 12 (1.0 %) | 없음 | 1.00 / 1.00 | 5242 / 5244 | 42 / 43 | 13 / 14 | 1.50 / 1.50 |
| fwd_230704 | 889 | 293 (33.0 %) | climb 35 | 1.00 / 1.00 | 2561 / 2922 | 84 / 80 | 57 / 47 | 0.81 / 1.08 |
| bag 091531 | 230 | 0 | 없음 | 1.00 / 1.00 | 2664 / 2664 | 19 / 19 | 8 / 8 | 1.03 / 1.03 |
| bag 102336 | 284 | 0 | 없음 | 1.00 / 1.00 | 3357 / 3357 | 49 / 49 | 18 / 18 | 1.31 / 1.31 |
| teleop 192753 | 297 | 0 | 없음 | 1.00 / 1.00 | 505 / 505 | 1 / 1 | 0 / 0 | 1.00 / 1.00 |
| cam 182612 | 218 | 0 | 없음 | 1.00 / 1.00 | 465 / 465 | 1 / 1 | 0 / 0 | 1.00 / 1.00 |

예전 bag 4개는 삭제 전에도 시야 축소가 0이었고, 지도 선 칸·성분·고립·조각이 삭제 후와
완전히 같다. V4 bag은 삭제 전 시야가 잘려 지도 선 칸이 적고(특히 fwd_222546 3573 vs 8622),
삭제 후에는 1.0 m 전체를 쓴다. `고립 조각`은 최종 지도에서 8칸 이하 성분 수로, 판 이음매
가짜 선의 거친 지표다.

### 시야가 줄어든 원인 (삭제 전 코드의 조건)

| bag | 구간 [s] | 프레임 | view [m] | 켠 조건 (파라미터/상태) |
|---|---:|---:|---:|---|
| v4_221725 | 143.0–147.1, 148.8–149.4, 150.7–152.8 | 105 | 0.36 / 0.50 | descent 상태 + `rock>=0.08` 또는 `|pf|>=3°` → `x_far_unsteady=0.50`; tip/경사 → `x_far_slope=0.36`; `imu_floor` 지형 투영 |
| fwd_222546 | 96.85–195.17 (중간 몇 프레임 정상) | 1421 | 0.45 | `pf>3°`에서 `on_deck=True`로 래치된 뒤 `deck_xfar=0.45`; 초반 climb 56프레임은 `x_far_slope=0.36`도 |
| rev_224028 | 101.9–102.6 | 12 | 0.50 | `rock>=0.08` → `x_far_unsteady=0.50` |
| fwd_230704 | 44.6–65.2 | 293 | 0.45 / 0.50 | `on_deck` 래치 → `deck_xfar=0.45`; 일부 `x_far_unsteady=0.50` |
| 예전 bag 4개 | — | 0 | 1.00 | 없음 |

코드 위치(삭제 전 `perception/stage.py`): `steady = rock<steady_rock(0.08) and |pf|<steady_pitch_deg(3°)`
→ `x_far_unsteady=0.50`; `tip(crest_guard)` 또는 `|pf|>=3°` → `x_far_slope=0.36`;
`pf>3°`면 `node.on_deck=True`, `pf<-3°`일 때만 해제, `on_deck or elev>0.01`이면 `deck_xfar=0.45`.
`imu_floor=true`면 경사/고도에서 `terrain.line_mask_profile`로 투영한다.

### fwd_v4_20261204T222546 상세 (모든 카메라 프레임, every=1)

- 2920프레임 중 **2841프레임(97.3 %)**, **98.32 s** (bag 기준 t=96.85–195.17) 동안 시야가 줄었다.
- view 분포: 0.45 m 2727프레임, 0.36 m 109프레임, 0.0 m(선 없음) 5프레임.
- 첫 축소는 t=96.85. t≈97.05에 차체 피치 5.81°, `slope_state=climb`가 되며
  `pf>3°`로 `on_deck`이 켜졌고, 그 뒤 `pf<-3°`가 한 번도 오지 않아 래치가 풀리지 않았다
  (이후 차체 피치 최소 -1.52°, 상태는 대부분 flat). 그래서 평지 프레임도 `deck_xfar=0.45`를 썼다.
- **첫 코너 시각 121.19 s**(odom heading이 45° 이상 0.4 s 유지, 이동 0.15 m 이후 기준)는
  축소 구간 안이다. 즉 첫 코너에 이미 0.45 m 시야였다.

## 2. 시야가 줄지 않은 프레임의 마스크 해시

| bag | 비교 프레임 | 해시 일치율 | 픽셀 XOR/합집합 (샘플) |
|---|---:|---:|---:|
| v4_221725 | 2037 | 100.0 % | 0.0 |
| fwd_222546 | 39 | 100.0 % | 0.0 |
| rev_224028 | 1153 | 100.0 % | — |
| fwd_230704 | 596 | 100.0 % | — |
| bag 091531 | 230 | 100.0 % | 0.0 |
| bag 102336 | 284 | 100.0 % | 0.0 |
| teleop 192753 | 297 | 100.0 % | 0.0 |
| cam 182612 | 218 | 100.0 % | 0.0 |

시야가 같으면 두 코드의 마스크는 **비트 단위로 같다**(해시 100 %, 샘플 픽셀 차이 0).
차이는 전부 삭제 전 코드가 `x_far`를 0.36/0.45/0.50 m로 자른 프레임에서만 생긴다.
(`mask_after_*`를 `imu` 모드로 비교하면 해시가 거의 다르다. `imu`는 `lowpass`와 카메라 피치가
달라서이며, 실제 `robot.yaml` 기본값 `lowpass`로 맞추면 위 표처럼 100 %다.)

## 3. IMU 피치 투영 보정 켬/끔 (삭제 후 코드)

같은 bag, 같은 프레임. `imu`=`camera_pitch_source: imu`(과제 요청), `rest`=고정, `lowpass`=현재 `robot.yaml` 기본값.
값은 `지도 선 칸 / 성분 수 / 고립 조각`(각 imu / rest / lowpass), 테이프 폭은 세 모드 모두 중앙값 2.0 cm.

| bag | 지도 선 칸 (imu/rest/lowpass) | 성분 수 | 고립 조각 | 테이프 중앙값 [cm] | BAGS_INDEX 메모 |
|---|---:|---:|---:|---:|---|
| v4_221725 | 7688 / 7706 / 7376 | 155 / 99 / 112 | 83 / 50 / 59 | 2.0 | 출발 자리 rest pitch 1.9° |
| fwd_222546 | 8917 / 8630 / 8622 | 220 / 194 / 196 | 133 / 117 / 119 | 2.0 | 출발 전후 제자리 회전; bag은 이미 이동 중 시작 |
| rev_224028 | 5433 / 5408 / 5244 | 59 / 58 / 43 | 19 / 27 / 14 | 2.0 | OpenCR 자체 이동 → 기본 0.33° |
| fwd_230704 | 2877 / 2809 / 2922 | 110 / 76 / 80 | 73 / 43 / 47 | 2.0 | 기울기 0.40°, `/lf/odom0` 사용 |
| bag 091531 | 2777 / 2634 / 2664 | 26 / 20 / 19 | 11 / 9 / 8 | 2.0 | — |
| bag 102336 | 3347 / 3280 / 3357 | 52 / 44 / 49 | 20 / 17 / 18 | 2.0 | — |
| teleop 192753 | 505 / 504 / 505 | 1 / 1 / 1 | 0 / 0 / 0 | 2.0 | — |
| cam 182612 | 464 / 460 / 465 | 1 / 1 / 1 | 0 / 0 / 0 | 2.0 | — |

- 세 모드 모두 지도 선 칸 차이는 작다(최대 −287칸, 약 −5 %). `rest`가 `imu`보다 고립 조각이
  적은 bag이 많지만(예: v4_221725 50 vs 83), 테이프 폭 중앙값은 모두 실제 2 cm다.
- **재생 한계:** 재생의 `rest_pitch_auto`는 모든 bag에서 0.33°로 끝났다. bag이 이미 움직이는
  상태로 시작해 `travel<0.005` 샘플이 확정되지 않았기 때문이다. 그래서 위 표의 `rest`는
  "고정 0.33°" 효과이고, BAGS_INDEX의 실차 1.9°(v4_221725)·0.40°(fwd_230704) 오측정을
  그대로 재현한 비교는 아니다. 이 항목은 **미확인**으로 둔다.

## 4. 회귀

- `PYTHONPATH=src/line_follower /home/rvlab/miniforge3/envs/lf_b_dl/bin/python -m pytest -q src/line_follower/test`
  → **207 passed, 6 skipped** (32.4 s).
- Isaac official_real 영상(`in/rbt121/in/runs_video/V4_official_real_{AB,BA}_r101`)을 2프레임마다
  재생한 마스크 해시:

| run | 설정 | 삭제 전 SHA | 삭제 후 SHA | 일치 |
|---|---|---|---|---|
| AB | 기본(rule.yaml) | `cae0e73ca581dec6` | `cae0e73ca581dec6` | 예 |
| BA | 기본(rule.yaml) | `4d00da8c49023082` | `4d00da8c49023082` | 예 |
| AB | A(real_board_a.yaml) | `04bad284f409fab6` | `04bad284f409fab6` | 예 |
| BA | A(real_board_a.yaml) | `405b7d74ffaf69db` | `405b7d74ffaf69db` | 예 |

프레임 수는 AB 503, BA 457(2프레임마다). 두 설정 모두 삭제 전후 마스크가 완전히 같다.

## 산출물

- [`fig_view_before_after.png`](fig_view_before_after.png) — bag별 시야 시간축, 삭제 전(빨강)/후(초록), 축소 구간 음영, 첫 코너 점선.
- [`fig_pitch_onoff.png`](fig_pitch_onoff.png) — imu/rest/lowpass별 지도 선 칸·고립 조각.
- [`metrics.json`](metrics.json) — 위 표의 원 수치, 축소 구간, 해시 일치율, 첫 코너, official 결과.
- 스크립트: [`replay_hill_delete.py`](replay_hill_delete.py), [`dump_masks.py`](dump_masks.py),
  [`analyze_hill_delete.py`](analyze_hill_delete.py), [`official_frames_hill_delete.py`](official_frames_hill_delete.py).
- 중간 파일(`out/`): `before.json`, `after.json`, `before_fwd_every1.json`, `mask_*.npz`,
  `official_*.json`, `segments.yaml`, `main_src/`. git에 넣지 않는다.

## 실제로 돌린 명령

```bash
# 삭제 전 소스
mkdir -p experiments/hill_delete_v4/out/main_src
git archive 1f80e3e5 src/line_follower | tar -x -C experiments/hill_delete_v4/out/main_src
# (그 복사본 stage.py에 node.view_debug만 추가; 계산 경로 변경 없음)

# 1) 삭제 전/후 재생 (preset A, 2프레임마다)
PYTHONPATH=experiments/hill_delete_v4/out/main_src/src/line_follower \
  /home/rvlab/miniforge3/envs/lf_b_dl/bin/python experiments/hill_delete_v4/replay_hill_delete.py \
  --label before --preset src/line_follower/config/real_board_a.yaml \
  --out experiments/hill_delete_v4/out/before.json
PYTHONPATH=src/line_follower /home/rvlab/miniforge3/envs/lf_b_dl/bin/python \
  experiments/hill_delete_v4/replay_hill_delete.py --label after \
  --preset src/line_follower/config/real_board_a.yaml --pitch-modes imu rest lowpass \
  --out experiments/hill_delete_v4/out/after.json

# fwd_222546 시야 축소 프레임 정확 수 (모든 프레임)
PYTHONPATH=experiments/hill_delete_v4/out/main_src/src/line_follower \
  /home/rvlab/miniforge3/envs/lf_b_dl/bin/python experiments/hill_delete_v4/replay_hill_delete.py \
  --label before_every1 --bags fwd_v4_20261204T222546 --every 1 \
  --preset src/line_follower/config/real_board_a.yaml --out experiments/hill_delete_v4/out/before_fwd_every1.json

# 2) 마스크 픽셀 비교용 덤프 (old/new, lowpass)
for bag in 20261204T091531_61cbb0d3 20261204T102336_f3d4fa4d teleop_20261204T192753 \
           cam_20261204T182612 fwd_v4_20261204T222546 v4_20261204T221725; do
  PYTHONPATH=experiments/hill_delete_v4/out/main_src/src/line_follower python experiments/hill_delete_v4/dump_masks.py \
    --bag $bag --preset src/line_follower/config/real_board_a.yaml --out experiments/hill_delete_v4/out/mask_before_$bag.npz
  PYTHONPATH=src/line_follower python experiments/hill_delete_v4/dump_masks.py \
    --bag $bag --preset src/line_follower/config/real_board_a.yaml --pitch default --out experiments/hill_delete_v4/out/mask_afterdef_$bag.npz
done

# 표/그림/metrics
/home/rvlab/miniforge3/envs/lf_b_dl/bin/python experiments/hill_delete_v4/analyze_hill_delete.py

# 3) 회귀
PYTHONPATH=src/line_follower /home/rvlab/miniforge3/envs/lf_b_dl/bin/python -m pytest -q src/line_follower/test
for code in before after; do for cfg in default a; do
  PYTHONPATH=<before|src>/line_follower python experiments/hill_delete_v4/official_frames_hill_delete.py \
    --label ${code}_${cfg} [--preset src/line_follower/config/real_board_a.yaml] \
    --out-dir experiments/hill_delete_v4/out
done; done
```

## 미확인 / 한계

- V4 bag `fwd_v4_20261204T230704`는 `/odom`이 (12.7, 7.3) m라서 BAGS_INDEX대로 **`/lf/odom0`**을
  입력으로 썼다. 다른 bag은 `/odom`이다.
- 예전 bag 4개의 구간은 공식 segments 파일이 없어 이전 `hill_off` 검토와 같은 짧은 구간
  (091531 34 s, 102336 20 s, teleop 20 s, cam 15 s)을 썼다.
- 표 1은 2프레임마다(≈15 Hz) 샘플이다. fwd_222546 절대 프레임 수만 every=1(2920프레임)로 다시 셌다.
- 첫 코너 시각은 odom heading 변화(45°, 0.4 s 유지)로 계산한 근사값이다. 영상 라벨/수동 확인은 하지 않았다.
- `rest` 피치 모드는 모든 bag에서 0.33°로 고정됐다(위 3절 한계). 실차 run의 1.9° 오측정 재현은 미확인.
- 지도 선 칸은 오프라인 재생 최종 지도이며, 폐루프 완주율이나 판단/제어 영향은 재지 않았다.

C_DONE
