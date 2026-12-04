# Remove hill view-shrink and crop the perception ROI

## 무엇을 바꿨나

경기장에 언덕이 없으므로, 언덕을 만나면 시야를 줄이던 마지막 알고리즘을 지웠다. 시야는 이제 항상 `min(LF_X_FAR, x_far_flat)` 하나다. 흔들림·경사·평대·내리막·지형 프로필에 따라 0.36/0.45/0.50 m로 줄이던 분기와 `crest_guard`, `tipped`, `level_pitch`, `terrain.*`, `imu_floor`, `hill_memory`, `slope_y_half`, `map_skip_pitch_deg`, `deck_far_crossline`을 런타임에서 없앴다. IMU 피치로 평지 흔들림을 보정하는 경로는 그대로 둔다.

카메라 영상 전체를 BEV로 펼치던 계산도 관심 영역(ROI)만 잘라서 한다. 바닥의 `x_near..x_far`, `±y_half` 사각형이 영상에서 투영되는 행·열만 워프하고, 블랙햇·얇은표시·조각·판 필터도 그 안에서 돈다. 출력은 다시 전체 BEV 배열에 붙여 `PerceptionOutput`의 모양·좌표 계약을 바꾸지 않는다. ROI 여유는 16칸(8 cm)이며, 필터의 가장 큰 이웃 반경(최대 10칸)과 이중선형 샘플링(1–2칸)을 덮는다.

정리한 것: `config/*.yaml`과 `experiments/isaac/params/*.yaml`에서 언덕 전용 키를 지웠고(키가 하나도 남지 않은 오버레이 10개 삭제), `rule_hill`·`rule_plane` 등록과 언덕 전용 도구 16개(12개 + 깨진 도구 4개)를 지웠다. `competition.yaml`과 `launch/`는 바뀌지 않았다.

## 기본 동작에 미치는 영향

- 시뮬 기본(`rule.yaml`, `x_far = 1.3 m`)에서는 시야가 줄지 않는다. `official_real` AB/BA 재생에서 선·유효 마스크 해시가 전후 같고(AB `cae0e73ca581dec6`, BA `4d00da8c49023082`), 조각 수도 같다(2.107 / 1.672).
- 실차 프리셋(`x_far_flat = 1.0 m`, `LF_X_NEAR = 0.350`, 12-04 보정값)에서 ROI는 `640×480` 영상의 행 31–44 %만 처리한다. 시야는 1.000 m로 유지되고, 처리 시간은 줄었다.
- 기본값·대회 설정을 바꾸지 않는다. 판단·제어 코드도 건드리지 않는다.

## 근거 요약

| 항목 | 값 | 출처 |
|---|---|---|
| 시야 거리 (fwd bag, 프리셋 A) | 최소 **1.000 m**, `view < 0.994 m` 프레임 **0** (1,460프레임, 2프레임마다) | `experiments/hill_roi/RESULT.md` G2 |
| 시야 축소 삭제 전 (같은 fwd bag) | 2,920프레임 중 **2,841프레임(97.3 %, 98.32 s)** 이 0.45 m 이하(0.45 m 2,727 + 0.36 m 109 + 선 없음 5), 첫 코너도 축소 구간 안 | `experiments/hill_delete_v4/RESULT.md` 1장 |
| 처리 시간 (fwd_222546, 1코어) | 평균 **8.44 → 7.43 ms**, p95 **11.26 → 9.77 ms** | `experiments/hill_roi/RESULT.md` G3 |
| 처리 시간 (시야 1 m bag 4개 범위) | 평균 **6.76–7.49 ms**(전 7.47–8.44), p95 **7.75–9.77 ms**(전 8.52–11.26) | `experiments/hill_roi/RESULT.md` G3 표 |
| 마스크·지도 동등성 (G1) | 5개 bag 5,953프레임 선/유효 일치율 **1.000**, 최종 지도 해시 **5/5 동일** (`3b3842b3a7959a0d`, `9dcab5873f6a4bab`, `7da1a39027cce977`, `029d999e9b5cfa6f`, `ab554aedfd93b7b9`) | `experiments/hill_roi/RESULT.md` G1 |
| 기본 설정 처리 시간 (G4) | AB **1.23 → 1.27 ms**, BA **1.12 → 1.22 ms** (마스크·조각 수 동일, 시야 1.3 m라 잘리는 행이 적음; 표 값은 1회 측정) | `experiments/hill_roi/RESULT.md` G4 |

## 검토

- 검토 C4: **막음 0**. 고치면 좋음 4묶음(ROI scale<1 정렬, 카메라 뒤 지면 가드, 보류 도구 정리, 낡은 문서)을 C5에서 반영. 기본 런타임·배포 설정 정상.
- 검토 C7: **push 가능 — 막음 0**. 고치면 좋음 1(비차단: 비정수 `near_scale` 잔차), 참고 2(그림 범례·PNG `pHYs`). 26e4b544의 두 ROI 가드 전후 출력 차이 0칸, 기본 `_roi_box`는 ±3° 피치에서도 전부 ROI로 잘림.

## 로컬 CI 5단계

- 기록된 전체 pytest: **217 passed, 6 skipped, 실패 0** (RESULT C5·C7, 각 1회).
- 이 PC에는 ROS 2가 없어 colcon build/test를 포함한 CI 5단계 전체는 로컬에서 돌리지 못했다. PR을 올릴 때 CI에서 확인한다.
- 458 tests라는 값은 이 가지의 `RESULT.md`·검토 기록에서 찾지 못해 적지 않는다(지어내지 않음).

## 폐루프 (official_real, Isaac 시뮬)

- 대회 조합(우리 인지 + judge 판단 + Python 제어, 0.25 m/s)으로 방향마다 팔마다 10회, 합계 40회. **20짝 모두 유효**(무효 재주행 0).
- 판정(주행 전 고정, `GATE.md` sha256 앞 16자리 `025cc437b076d84b`): **AB·BA 모두 다섯 항목 통과 → 폐루프 통과(V4 보다 나쁘지 않음)**.
  - (가) 진행 중앙값: AB `-0.000 m` (p 0.6684), BA `+0.001 m` (p 0.1868).
  - (나) 완주: AB `0/10` 대 `0/10`, BA `0/10` 대 `2/10` (Fisher p 0.4737).
  - (다) `lat_p95` 차: AB `+0.00 cm`, BA `+0.06 cm`; `lat_mean` 차: AB `-0.01 cm`, BA `+0.00 cm`.
  - (라) CAND 새 실패 위치: AB 없음, BA `14.255 m` 1회(같은 위치 2회 이상 없음).
  - (마) 시야 중앙값 1.285 m 대 1.285 m, 0.8 m 아래 프레임 0 % 대 0 %.
- **비교 구간 한계:** V4는 AB 약 7.77 m, BA 약 6.72 m의 삼거리에서 끝난다. CAND BA는 2회 완주하고 1회 14.26 m까지 갔지만, 두 팔 공통 비교 구간은 AB 약 7.77 m, BA 약 6.72 m까지다. 완주 횟수만으로 우열을 말하지 않고, 같은 맵·같은 조합의 앞선 배치에서도 기준선 완주는 드물었다(fork_cl JUDGE 1/6).
- 이 결과는 시뮬 폐루프이며 실차·재생 결과와 섞지 않는다. 전체 표와 그림은 `experiments/hill_roi/closed_loop/RESULT_CL.md`에 있다.

## 그림

- `experiments/hill_roi/fig_view_series.png` — bag별 시야 시계열(삭제 전 0.45 m vs 후 1.0 m).
- `experiments/hill_roi/fig_corner_map.png` — 첫 코너 지도, 삭제 전/후.
- `experiments/hill_roi/fig_roi_area.png` — 전체 화면과 실제 처리 ROI crop.
- `experiments/hill_roi/fig_time.png` — 프레임당 인지 시간 평균·p95 전후.
- `experiments/hill_roi/closed_loop/fig_cl_lateral.png` — 폐루프 횡오차(호 길이 vs cm, ±2/±6 cm).
- `experiments/hill_roi/closed_loop/fig_cl_view.png` — 폐루프 시야 거리(진행 거리 vs m, 0.8 m 기준선).

## 알려진 한계와 남은 일

- 실차 확인은 12-05에 따로 한다. 이 PR의 시뮬 폐루프는 평평한 판 + 2 cm 선으로 그린 Isaac 결과이고, 판 무늬·이음매가 없다. seed가 고정이라 주행 간 흩어짐이 작다(AB progress 표준편차 0.001 m; BA V4 0.001 m, CAND 3.673 m — CAND BA 2회 완주·1회 14.26 m 때문).
- 카메라 실측 보정은 별도 건으로 분리한다. **이 PR은 12-04 보정값(`calib_real_1204.yaml`)을 유지**하고, 12-05 실측값은 넣지 않는다.
- 단일 구현(실차) 수치는 **미확인**이다. ROS launch 기동도 이 PC에서는 미확인이다(배포 config가 선언된 키만 쓰는 시험으로 대체).
- 보조 조건(두 코드에 같은 `fork_deadend` 판단 파일을 얹어 삼거리를 지나가는 짝)은 본 배치와 합치지 않고 `RESULT_CL.md`에 따로 적는다. 이 PR 본문 작성 시점에는 진행 중이다.

## 되돌리는 법

- 이 PR을 revert하면 main V4(`1f80e3e5`)의 언덕 시야 축소·지형 투영과 전체 화면 BEV 경로가 그대로 돌아온다. 런타임에 켜고 끄는 스위치는 따로 두지 않았다(코드 삭제).
- ROI 잘라내기만 되돌리려면 `vision.py`의 `roi_view`/`bev_roi`/`roi_row0`를 쓰지 않는 이전 `line_mask`·`line_mask_blackhat`·`reject_shaded` 구현으로 되돌리면 된다. 출력 계약은 같으므로 다른 파일은 고칠 필요가 없다.
