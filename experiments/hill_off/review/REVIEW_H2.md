# 언덕 처리 제거 — H2 검토·재측정 (2026-12-04)

검토자·측정자 H2(DeepSeek). 대상: 브랜치 `p/remove-hill-20261204`, `git diff e8e51267..HEAD -- src`.
산출물은 이 폴더(`experiments/hill_off/review/`)에만 두었다. `src/`·`config/`·`launch/`는 고치지 않았다.

## 1. 검토 지적 표

`git diff e8e51267..HEAD -- src`(118 insertions / 2115 deletions, 파일 22개)와 현재 소스를 읽고,
삭제 속성·파라미터를 전수 grep 했다. "이상 없음"은 확인 결과 문제가 없다는 뜻이다.

| # | 위치 | 내용 | 심각도 |
|---|---|---|---|
| 1 | `src/line_follower/line_follower/perception/stage.py:108-112` (삭제 전 `e8e51267:.../stage.py:192-207`) | **평지 흔들림 시야 축소가 사라짐.** 삭제 전 `x_far = x_flat if steady else min(x_flat, x_far_unsteady)`였고 `steady = rock<steady_rock and |pf|<steady_pitch_deg`. 지금은 `steady = rock<steady_rock`만 남고 `x_far = x_far_flat` 고정이다. 즉 평지에서도 `rock≥0.08 rad/s` 또는 `|피치|≥3°`면 삭제 전에는 0.50 m로 줄였는데 지금은 1.28–1.30 m를 그대로 쓴다. 실측 4 bag은 최대 rock 0.06이라 기본값에서 발동 0회(삭제 전/후 지도 완전 동일). 그러나 `steady_rock=0.001` 민감도에서는 삭제 전 view 0.50 m·지도 1864칸 vs 삭제 후 1.28 m·6725칸으로 갈린다(§3.4). 재고표 1.8을 [H]로 본 판단은 "흔들림 시 축소는 언덕 대응"이라는 전제인데, 실제로는 평지 가감속에서도 켜질 수 있는 경로다 | **보통** |
| 2 | `src/line_follower/line_follower/perception/stage.py` (삭제 전 `:282-289`) | 재고표가 **[F] 평지 공용**으로 분류한 `far_add_unsteady`(흔들림 중 먼 밴드 add-only) 블록이 `x_far` 축소 블록과 함께 삭제됐다. 기본 `far_band=false`,`far_add_unsteady=false`라 기본·실측 영향은 0. 분류와 삭제가 어긋난 점만 남는다 | 사소 |
| 3 | `src/line_follower/line_follower/node_core.py:248-262`(삭제), 현재 `:303` | `imu_slip`/`climb_slip`/`v_enc`/`acc_bias`/`v_imu`가 삭제돼 /odom 거리 보정이 없어졌다(삭제 전 `robot.yaml`은 `imu_slip: true`). 실측 4 bag에서 최대 filtered rock 0.06 < `imu_slip_rate` 0.3이라 발동 0 → old/new 지도 동일. 부수적으로 `rest_pitch_auto` 표본 조건에서 `v_enc<0.02` 가드가 빠져 `travel<0.005`만 본다(정지 중 바퀴만 도는 경우 표본이 계속 쌓임) | 사소 |
| 4 | `src/line_follower/line_follower/node_core.py:339-352`(삭제) | IMU 고도 `elev` 적분 삭제. 실측 최대 elev 0.0011 m로 `imu_floor_min_h` 0.008 / `map_hill_elev` is_hill 기준 0.015 미만 → 발동 0 | 사소 |
| 5 | `src/line_follower/line_follower/line_map.py:162,626,643` | **miss·확인 규칙**: `miss` 층 할당이 `miss_confirm>1`로 단순화(삭제 전 `or map_hill_elev`), `req = far_confirm`, `miss_req = miss_confirm`. 제거된 것은 deck/hill 분기뿐이고 평지 규칙은 그대로다. 실측 old/new 지도 칸·고립·폭이 4 bag 모두 동일 | 이상 없음 |
| 6 | `split/*`, `planning/*`, `control/*` | 삭제 속성 전수 grep: `node.elev`·`node.slope_state`·`on_deck`·`rise_cut`·`terrain_prof`를 직접 읽는 곳 없음. `split/common.py:72-73`, `split/perception_node.py:63`는 `getattr(..., 'elev', 0.0)`, `getattr(..., 'slope_state', 'flat')` 기본값을 쓰고, `perception_node.py:38`이 `self.slope_state='flat'`을 스스로 설정한다. `control/rule.py:53-54`는 `pitch_f`/`v_hill`만 읽는다. **AttributeError 날 곳 없음** | 이상 없음 |
| 7 | `src/line_follower/config/{rule,robot}.yaml`, `src/line_follower/launch/*` | 삭제 키 잔존 없음. 선언된 94개와 대조했고, 의도적으로 남긴 `v_hill`(제어)만 있다. `map_hill_elev`·`deck_crest_deg`·`imu_slip` 등은 yaml에서도 제거됨 | 이상 없음 |
| 8 | `experiments/isaac/params/*.yaml` | 삭제 키가 **30+ 파일**에 남는다: `v10_hill_pathmap.yaml:7-10`, `v9_raw.yaml:7-10`(둘 다 `crest_guard/deck_crest_deg/hill_blackhat/map_hill_elev`), `climb07.yaml:7-14`(`x_far_climb` 등), `hillview.yaml:7-17`(`view_switch/hill_far_*`), `real_pose_guard*.yaml:3-8`(`elev_*`,`imu_slip_max_s`), `crest_*.yaml`, `deck_*.yaml`, `descent*.yaml`, `risecut06.yaml`, `elev_guard.yaml`, `V3/V4/V6*Hill*.yaml`. ROS 2는 미선언 오버라이드를 조용히 무시하므로 시작 오류는 아니지만(이 환경에 `rclpy`가 없어 실행 확인은 **미확인**), "오버레이가 적용됐다"고 믿고 비교하면 설정이 빠진 채 돌게 된다(R7 함정과 같은 종류) | **보통** |
| 9 | `docs/REAL_ROBOT_SETUP.md:70` | 실행 확인 절차가 `ros2 param get /follower_node x_far_slope`를 안내한다. 이제 미선언 파라미터라 이 명령은 실패한다(운영자 대면) | **보통** |
| 10 | `docs/PERCEPTION_STATUS.md:7,11-12`; `docs/VERSIONS.md:20-24`; `docs/PERCEPTION_HANDOFF.md:200-202,245-261` | 기본값·기능 설명이 삭제 전(V10) 상태다. `map_hill_elev`, `elev_*`, `imu_slip`, `deck_*`, `x_far_slope/unsteady`, `crest_guard`가 여전히 기본값처럼 적혀 있다 | 사소 |
| 11 | `line_map.py:72,136,333,381`, `perception/p_line_lut.py`, `perception/noline_lut.py` | hill 축(`nl_hill`, p_line hill)이 남아 있다. 인지 단계가 항상 `slope='flat'`을 넘겨 실제로는 미작동이고 `map_noline`/`map_p_line`은 기본 꺼짐이다. "선택적 슬롯은 유지" 방침과 일치하므로 결함은 아니다 | 사소 |

### 판단(planning/)·제어(control/)·split/ 전수 확인

```
grep -rn "v_enc|acc_bias|rest_acc|v_imu|slip_events|t_odom|terrain_prof|rise_cut|on_deck|\.slope_state|\.elev\b" src/line_follower/line_follower
```
→ `split/perception_node.py:38,63`, `split/control_node.py:26,28,46,48`, `split/common.py:72-73`만 나오고
모두 자기 속성을 설정하거나 `getattr(..., 기본값)`으로 읽는다. `planning/`, `control/`에는 0건.

## 2. 시험 (할 일 1d)

```
PYTHONPATH=src/line_follower python3 -m pytest -q src/line_follower/test
→ 203 passed, 6 skipped (61.5 s)
```
H1의 RESULT.md 수치와 일치한다. 삭제된 시험(`test_slope_tracker`, `test_deck_far`, `test_hill_elev_map`,
`test_hill_off`)이 참조하던 헬퍼는 `test/_bev_helpers.py`로 옮겨 남은 시험이 통과한다.

## 3. 재측정 (할 일 2)

### 3.1 방법

- 입력: `experiments/hill_off/in/bags/`(읽기 전용) 4 bag, `experiments/hill_off/in/segments.yaml`의
  **`use` 구간 전체**. H1처럼 출발 전 정지 구간만 쓰지 않았다.
- 카메라 프레임은 3프레임마다(≈10 Hz) 처리. odom/imu는 각 처리 프레임 시각까지 전부 실제
  `PoseEstimator`에 넣었다.
- 환경: `LF_CAMERA_CALIB=experiments/hill_off/in/calib_c.yaml`, `LF_X_NEAR=0.350`.
- 실행: `taskset -c 0-7 nice -n 10 /home/rvlab/miniforge3/envs/lf_b_dl/bin/python`,
  `PYTHONPATH=src/line_follower:experiments`.
- 3조건
  1. **삭제 전 기본**: `git archive e8e51267 src/line_follower`를 `review/out/old_src/`에 풀어
     `PYTHONPATH=review/out/old_src/line_follower:experiments`로 같은 스크립트 실행(삭제 전 `robot.yaml` 그대로).
  2. **삭제 후 기본**: 현재 `PYTHONPATH=src/line_follower:experiments`.
  3. **삭제 후 + IMU 피치 보정 끔**: 2에 `camera_pitch_source: rest` 오버라이드.
- 스크립트: [`replay_review.py`](replay_review.py), 그림: [`make_figs.py`](make_figs.py).

### 3.2 결과 표 (use 구간 전체)

테이프 실제 2 cm. 처리 시간은 `PerceptionStage.process` 1프레임.

| bag | 조건 | 프레임 | hill-active | 시야 p05/중앙 [m] | 테이프 중앙 [cm] | 지도 선 칸 | 고립 조각 | 선 폭 [cm] | 처리 ms 평균/p95 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 091531 (자율) | 삭제 전 기본 | 145 | 0 | 1.28/1.28 | 2.00 | 6725 | 267 | 2.00 | 4.88/5.27 |
| 091531 (자율) | 삭제 후 기본 | 145 | 0 | 1.28/1.28 | 2.00 | 6725 | 267 | 2.00 | 4.84/5.89 |
| 091531 (자율) | 삭제 후 + 피치보정 끔 | 145 | 0 | 1.28/1.28 | 2.00 | 6906 | 278 | 2.20 | 3.65/4.72 |
| 102336 (자율) | 삭제 전 기본 | 310 | 0 | 1.28/1.28 | 2.00 | 7092 | 264 | 2.20 | 4.86/6.10 |
| 102336 (자율) | 삭제 후 기본 | 310 | 0 | 1.28/1.28 | 2.00 | 7092 | 264 | 2.20 | 4.82/5.71 |
| 102336 (자율) | 삭제 후 + 피치보정 끔 | 310 | 0 | 1.28/1.28 | 2.00 | 6946 | 272 | 2.20 | 3.87/5.99 |
| teleop (조종) | 삭제 전 기본 | 1184 | 0 | 1.28/1.28 | 2.00 | 20237 | 787 | 2.00 | 4.63/7.65 |
| teleop (조종) | 삭제 후 기본 | 1184 | 0 | 1.28/1.28 | 2.00 | 20237 | 787 | 2.00 | 3.63/6.00 |
| teleop (조종) | 삭제 후 + 피치보정 끔 | 1184 | 0 | 1.28/1.28 | 2.00 | 20531 | 775 | 2.00 | 3.24/4.39 |
| cam (조종) | 삭제 전 기본 | 1463 | 0 | 1.28/1.28 | 2.00 | 20474 | 926 | 2.10 | 3.88/6.51 |
| cam (조종) | 삭제 후 기본 | 1463 | 0 | 1.28/1.28 | 2.00 | 20474 | 926 | 2.10 | 3.33/4.65 |
| cam (조종) | 삭제 후 + 피치보정 끔 | 1463 | 0 | 1.28/1.28 | 2.00 | 20243 | 879 | 2.00 | 3.28/4.53 |

- **언덕 처리가 켜진 프레임 비율(삭제 전 기본)**: 4 bag 모두 **0/145, 0/310, 0/1184, 0/1463 = 0 %**.
  최대 |IMU 피치| 1.68/1.97/1.90/2.58°로 `steady_pitch_deg` 3° 미만, 최대 filtered rock
  0.037/0.050/0.060/0.054 rad/s로 `steady_rock` 0.08 미만, 최대 elev 0/0.0011/0/0.0013 m.
  즉 이 구간들에서도 언덕 상태기·시야 축소·고도 보호는 한 번도 켜지지 않았다.
- **삭제 전 기본 == 삭제 후 기본**: 4 bag 모두 지도 선 칸·고립·선 폭·테이프 폭이 완전히 같고,
  프레임별 유효 시야도 **최대 차이 0.0 m, 다른 프레임 0개**(공통 145/310/1184/1463).
- **피치 보정 끔(rest)**: 지도가 달라진다(칸 −231 ∼ +294, 선 폭 2.0→2.2 cm 등). H1의 noIMU
  방향과 일치하며, 평지에서도 IMU 투영 보정이 지도에 영향을 준다는 뜻이다.
- 처리 시간은 삭제 후가 대체로 약간 빠르다(평균 −0.04 ∼ −1.00 ms). p95는 091531만 +0.6 ms,
  나머지는 −0.4 ∼ −1.9 ms다. 언덕 분기가 빠진 효과로 보이나, 측정 장비·캐시 영향이 섞여 있다.

### 3.3 그림

| 그림 | 내용 |
|---|---|
| [`figs/fig_view_use_segments.png`](figs/fig_view_use_segments.png) ([small](figs/fig_view_use_segments_small.jpg)) | bag별 use 구간 유효 시야(삭제 전/후/피치보정 끔). 삭제 전·후 선이 완전히 겹친다 |
| [`figs/fig_metrics_use_segments.png`](figs/fig_metrics_use_segments.png) ([small](figs/fig_metrics_use_segments_small.jpg)) | 지도 칸·고립·테이프 폭·처리 시간 3조건 비교 |

### 3.4 지적 1의 코드 경로 확인(합성 민감도, 기본값 아님)

기본값에서는 rock이 0.08을 넘지 않아 삭제 전/후가 같다. 삭제된 경로가 실제로 평지 동작을
바꾸는지 보려고 `steady_rock=0.001`로 낮춰 bag 091531을 다시 쟀다(그 외 동일).

| 조건 | 시야 중앙 [m] | 시야 축소 프레임 | 지도 칸 | 고립 | 선 폭 [cm] |
|---|---:|---:|---:|---:|---:|
| 삭제 전 + `steady_rock=0.001` | 0.50 | 145/145 | 1864 | 79 | 3.0 |
| 삭제 후 + `steady_rock=0.001` | 1.28 | 0/145 | 6725 | 267 | 2.0 |

삭제 전에는 `not steady` 프레임에서 `x_far_unsteady`(0.50 m)로 줄었고, 삭제 후에는 같은
프레임에서도 `x_far_flat`(1.28 m)을 쓴다. 지적 1의 메커니즘이 확인된다.

## 4. 결론

- 삭제 전/후 기본값은 실물 4 bag의 use 구간 전체에서 **지도·테이프·시야가 동일**했다. H1의
  "삭제 후 == 삭제 전 hill_off+IMU" 주장은 이 구간들에서 성립한다.
- 다만 `x_far` 축소 경로(지적 1)와 `far_add_unsteady`(지적 2)는 평지에서도 켜질 수 있는
  코드가 함께 사라졌다. 기본 bag에서는 발동하지 않았지만, 실제 주행에서 몸이 더 흔들리면
  삭제 전과 달라진다. 의도한 제거인지 팀이 확인해야 한다.
- 런타임 AttributeError는 없고, `src/` 설정·launch도 깨끗하다. 남은 위험은 실험 오버레이(지적 8)와
  운영 문서(지적 9·10)다.

## 요약 (5줄)

1. `src` diff를 읽고 삭제 속성을 전수 grep한 결과, 판단·제어·split에 `AttributeError` 위험은 없었고 `src` config/launch에 삭제 키도 없었다.
2. 가장 중요한 지적은 `stage.py`의 `x_far_unsteady` 축소 경로 삭제(보통)다. 기본값 4 bag에서는 rock<0.08이라 발동 0회였지만, `steady_rock=0.001` 민감도에서 삭제 전 0.50 m/1864칸 vs 삭제 후 1.28 m/6725칸으로 갈렸다.
3. use 구간 전체 재측정에서 삭제 전 기본과 삭제 후 기본은 4 bag 모두 지도 칸·고립·선 폭·테이프 폭·프레임별 시야가 완전히 같았고, 언덕 활성 프레임은 삭제 전에도 0 %였다.
4. `camera_pitch_source=rest`로 IMU 피치 보정을 끄면 지도가 달라져(칸 −231∼+294) 평지에서도 IMU 투영 보정이 유효함을 확인했다. pytest는 203 passed / 6 skipped였다.
5. 남은 정리는 `experiments/isaac/params`의 삭제 키 30+ 파일(보통)과 `REAL_ROBOT_SETUP.md`·`PERCEPTION_STATUS.md`·`VERSIONS.md`의 낡은 안내(보통/사소)다.

H2_DONE
