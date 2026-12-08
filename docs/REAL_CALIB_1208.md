# 실차 카메라 외부 파라미터 미터 캘리브레이션 (`calib_real_1208.yaml`, 2026-12-08)

`calib_real_1205.yaml`은 40 cm 단일 자리 체커보드 solvePnP로 피치를 추정해 원거리(`100~130 cm`) 가로선이 실제로 `-1.2 ~ -2.2 cm` 가깝게 당겨지는 편향이 있었다.  
2026-12-08에 차축(`x = 0`) 기준 **`40, 60, 80, 100, 120, 130 cm` 전체 폭 가로선 밑변** + **중앙 x축(`y = 0`) 기준 48 cm 직진 주행(`0.01 m/s`)** 두 회차(`straight_001ms_20261208T212347`, `rest10_straight_001ms_20261208T213513`)로 외부 파라미터 4종(`cam_h, pitch, roll, yaw`)을 재측정해 opt-in 파일 `src/line_follower/config/calib_real_1208.yaml`을 추가한다.

## 1. 사용 방법 (opt-in, 기존 기본값 유지)

```bash
ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1208.yaml x_near:=0.350 ...
```

- 기존 기본값(`calib_real_1205.yaml`) 및 시뮬레이션 기본 경로는 건드리지 않는다.
- `yaw` 키는 `MOUNT_YAW`를 지원하는 브랜치(`p5/combo_pp7`, PR #26)에서 자동 로드되며, `main`의 `vision.py`에서는 오류 없이 무시된다.

## 2. 측정값 비교 (`40 ~ 130 cm` 6개 가로선 밑변 기준)

| 거리 | `calib_real_1205` (`rest10` / `straight`) | **`calib_real_1208`** (`rest10` / `straight`) |
|---|---|---|
| 40 cm | `-3.9 mm` / `-1.8 mm` | `-1.7 mm` / `+0.4 mm` |
| 60 cm | `-6.3 mm` / `-4.2 mm` | `-1.7 mm` / `+0.3 mm` |
| 80 cm | `-5.4 mm` / `-6.1 mm` | `+2.7 mm` / `+1.7 mm` |
| 100 cm | `-12.2 mm` / `-12.3 mm` | `-0.1 mm` / `-0.2 mm` |
| 120 cm | `-19.3 mm` / `-21.8 mm` | `-2.0 mm` / `-4.4 mm` |
| 130 cm | `-18.2 mm` / `-19.6 mm` | `+2.6 mm` / `+1.3 mm` |
| **전 구간 RMS** | **12.49 mm / 13.05 mm** | **5.31 mm / 5.04 mm** |

## 3. 파라미터 요약 및 물리 충격 여부 검증

- `cam_h`: `0.1141 m` → **`0.1143 m`**
- `pitch`: `0.011877 rad` (`+0.6805°`) → **`0.013273 rad` (`+0.7605°`)**
  - `overlay_4th.yaml`(`camera_pitch_source: rest`)에서 `REST_PITCH (0.3300°) + calib.pitch = +1.0905°`.
  - 실험실 바닥이 중력 대비 약 `+0.54°` 기울어 정지 IMU pitch가 `+0.87°`였으므로, 바닥 기울기 영향이 없는 `REST_PITCH 0.33°` 기준으로 차감했다.
- `roll`: `-0.006789 rad` (`-0.3890°`) → **`-0.007146 rad` (`-0.4094°`)**
- `yaw`: `0.027402 rad` (`+1.5700°`) → **`0.024367 rad` (`+1.3961°`)**
  - 거치 각도(`rest10 -0.71°`, `straight +0.59°`)를 48 cm 직진 주행 중앙선 이동량으로 소거한 결과 두 회차가 `+1.406°` / `+1.386°`(`0.020°` 차)로 일치.
- 3회 독립 촬영(`21:01 p5_pp7_09`, `21:23 straight`, `21:35 rest10`) 간 `pitch` 편차 `0.02°` 이내, `roll` 편차 `0.09°` 이내로 물리적 카메라 틀어짐 없음 확인.

## 4. 재현 스크립트

- `experiments/real_calib_1208/fit_metric_calib_1208.py` (원본 MCAP은 R10에 따라 git 미포함)
