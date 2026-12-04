# 언덕 시야 축소 삭제 + 관심 영역(ROI) 잘라내기 — 판정 기준 (C2, 2026-12-05)

브랜치 `p/remove-hill-v4-20261205`. 기준 코드는 **이 문서를 커밋한 시점의 HEAD**
(`0e1884da`, main V4 `1f80e3e5` + 언덕 알고리즘 삭제)이고, 시야는 `config/real_board_a.yaml`의
`x_far_flat: 1.0`으로 고정한다. 실차 bag은 읽기 전용 symlink(`experiments/hill_roi/in_bags*`)로
`/home/rvlab/26_robotprogramming_project/`의 원본을 쓴다.

## G1 — 마스크·지도 동등성 (ROI 안)

실차 bag: `in_bags_v4/4_v4_autonomous`의 `v4_20261204T221725`, `fwd_v4_20261204T222546`,
`rev_v4_20261204T224028`, `fwd_v4_20261204T230704` + `in_bags`의 teleop 1개 이상
(`teleop_20261204T192753`). 카메라 모델 `calib_real_1204.yaml`, `LF_X_NEAR=0.350`,
`real_board_a.yaml`, 카메라 2프레임마다(≈15 Hz) 같은 프레임.

- 관심 영역 = BEV 행 `x_near..x_far_flat`, 열 `±y_half`. 비교는 이 영역 안에서만 한다.
- **같은 프레임 마스크 일치율**: 선 마스크(`line>0`)와 유효 마스크(`valid>0`) 각각,
  프레임별 `(기준 == 바뀜)` 칸 비율의 평균 ≥ 0.99, 그리고 일치율이 0.99 미만인 프레임 0개
  (유효 마스크는 기하학만 보므로 사실상 100 %여야 한다).
- **프레임 간 차이 IoU**: 두 코드의 선 마스크를 프레임별로 `IoU = |교집합| / |합집합|`
  (관심 영역 안)로 재고, 그 평균 ≥ 0.99 (빈 프레임은 합집합 0이면 1로 센다).
- **최종 지도**: `map.grid` 해시가 같거나, 다르면 지도 IoU ≥ 0.99.
- 실패하면 코드를 고치고 다시 잰다. 허용 오차를 넘기면 커밋하지 않는다.

## G2 — 시야가 줄지 않음

`fwd_v4_20261204T222546` 전 구간(사용 구간, 카메라 모든 프레임)에서
`view = obs.valid`가 있는 가장 먼 BEV 행의 거리(=`X_FAR - row*RES`)를 잰다.
`view >= x_far_flat - 0.005 m`인 프레임이 전부여야 하고, **줄어든 프레임 0**.
(기준 코드에서도 이 bag은 97.3 %가 0.45 m로 줄었다. 새 코드는 고정 1.0 m여야 한다.)

## G3 — 처리 시간 (PC 1코어)

`taskset -c 15`로 고정한 PC에서 같은 bag·같은 프레임의 프레임당 인지 시간
(`PerceptionStage.process` 벽시계)을 잰다. 평균과 p95가 **둘 다** 기준보다 작아야 한다
(하나라도 늘면 실패). bag은 `fwd_v4_20261204T222546` 사용 구간 전체, 2프레임마다.

## G4 — 회귀

- `PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test` 전체 통과.
- 기본 설정(`rule.yaml`)에서 Isaac `official_real` 기록 영상
  (`V4_official_real_AB_r101`, `V4_official_real_BA_r101`)을 2프레임마다 재생
  (`experiments/real_board_trial/official_frames.py` 방식)해 전후 마스크 해시와
  조각 수·시간 표를 남긴다. 마스크가 같아야 한다(기본 설정은 `far_band` 등 시야 축소
  경로가 없으므로 ROI 잘라내기만으로 값이 바뀌면 안 된다).

## 제외

- 언덕 맵(`hillv` 등) 회귀는 언덕 기능을 지웠으므로 **대상 아님**. 폐루프 완주율은 리드가
  따로 잰다.
- 실차 bag·Jetson·외장하드는 읽기 전용. push 하지 않는다.

## 판정 순서

G1·G2·G3·G4를 모두 통과해야 완료. 숫자와 돌린 명령은 `experiments/hill_roi/RESULT.md`에
적고, 마지막 줄은 `C2_DONE`.
