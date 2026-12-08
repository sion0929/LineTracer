# Real-Board Black-Hat Parameter Tuning via Non-Circular Multi-View GT (2026-12-08)

## 요약

실차 ROS 2 MCAP bag 24개(총 1,977 키프레임, 1,384,861 GT 픽셀)에서 Black-hat과 독립적인 **다중시점 ECC 정렬 GT**를 구축하고, Train / Val / Locked Holdout Test로 bag 단위 분할해 Black-hat 파라미터를 최적화했습니다.

- **핵심 발견**: 기존 기본값(`bh_min=30.0, bh_rel=0.25`)은 밝은 나무판(`ground ≈ 205`)과 천장 반사 구간(`ground ≈ 230`)에서 `0.25 * ground = 51~58`이 `bh_min=30`을 덮어써 원거리·반사 테이프(`diff ≈ 36~55`)를 대거 탈락시켰습니다.
- **최적 설정 (opt-in overlay, 코드 수정 없음)**:
  - 균형형 추천 [`overlay_blackhat_tuned.yaml`](../src/line_follower/config/overlay_blackhat_tuned.yaml): `rule.bh_kernel: 9`, `rule.bh_min: 36.0`, `rule.bh_rel: 0.18`, `rule.bh_edge_fill: 0`, `rule.thin_open: 3`
  - 보수형 대안 [`overlay_blackhat_strict.yaml`](../src/line_follower/config/overlay_blackhat_strict.yaml): `rule.bh_kernel: 9`, `rule.bh_min: 38.0`, `rule.bh_rel: 0.15`, `rule.bh_edge_fill: 1`, `rule.thin_open: 3`

## GT 구축 및 데이터 분할

- **비순환 GT 파이프라인** (`experiments/blackhat_gt/gt_builder.py`):
  1. 나무판 내부 분할 (CIE Lab `b* >= 132` + HSV, 대면적 성분 `>= 1800`셀, FOV 경계 테이프 보호)
  2. 2-pass 대형 가우시안(`σ = 5 cm`) 배경 정규화 반사율 (Black-hat 미사용)
  3. 온보드 테이프 영역 한정 Euclidean ECC 서브픽셀 정렬 + 근거리 가중 65백분위 융합 (반사·원거리 흐림 복원)
  4. 테이프 경계 1셀 + 미관측 원거리 모호 영역 ignore 마스크
- **Bag 단위 분할** (`V3_03`은 odom 점프로 제외):
  - **Train (12 bags, 963 kfs)**: `p5_pp7_01/02/04`, `V3_01/07`, `V2_01/03`, `ssd_02/04/09/11/13`
  - **Val (6 bags, 487 kfs)**: `p5_pp7_03/05`, `V3_06`, `V2_02`, `ssd_03/12`
  - **Locked Holdout Test (6 bags, 527 kfs)**: `p5_pp7_06`, `V3_08`, `V2_04`, `ssd_07/10/15`

## Locked Holdout Test 결과 (미공개 6개 bag, 527 키프레임)

| 설정 | 파라미터 (`k=9, thin_open=3`) | Precision | Recall | **F1** | **IoU** | **원거리 R (0.75–1.1m)** | **Glare R** | **Dark R** | **1cm/2cm F1 (원거리)** | Off-board FP | CPU |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Baseline (`real_board_a`) | `min=30.0, rel=0.25, ef=0` | 0.9749 | 0.8186 | 0.8900 | 0.8017 | 0.719 | 0.753 | 0.796 | 0.9108 (0.8612) | 3.7 px/f | 1.82 ms |
| **Balanced (`overlay_blackhat_tuned`)** | **`min=36.0, rel=0.18, ef=0`** | 0.9685 | **0.8690** | **0.9160** | **0.8451** | **0.800 (+8.1%p)** | **0.828 (+7.5%p)** | **0.807** | **0.9331 (0.9011)** | **3.3 px/f** | 1.89 ms |
| **Strict-P (`overlay_blackhat_strict`)** | `min=38.0, rel=0.15, ef=1` | **0.9753** | 0.8415 | 0.9035 | 0.8239 | 0.759 (+4.0%p) | 0.797 (+4.4%p) | 0.779 | 0.9226 (0.8830) | **2.8 px/f** | 2.13 ms |

- **통계적 검정 (`overlay_blackhat_tuned` vs Baseline)**:
  - 짝지은 프레임별 Wilcoxon: 전체 ΔF1 = `+0.0257` (95% CI `[+0.0206, +0.0310]`, `p = 7.85e-32`), 원거리 ΔF1 = `+0.0525` (`p = 1.83e-33`)
  - Bag 단위 부트스트랩 95% CI: `[+0.0207, +0.0313]` — **Holdout 6/6 bag 전부 개선** (Val 포함 12/12 전부 개선)
  - `thin_open=3`은 퍼즐매트 이음새 제거에 필수 (`0`/`2`로 낮추면 모든 커널에서 점수 하락)
  - `p5_pp7_06` 실제 `LineMap` 전체 랩 재생: 12,238셀(34 components) → 12,509셀(30 components), 가짜 가지·판 밖 잡음 0건

## 사용 방법

기존 `real_board_a.yaml` 뒤에 오버레이로 붙입니다 (기본 설정 불변):

```bash
P=$(ros2 pkg prefix line_follower)/share/line_follower/config
ros2 launch line_follower robot.launch.py \
  extra_params:=$P/competition.yaml,$P/real_board_a.yaml,$P/overlay_blackhat_tuned.yaml
```

## 재현 명령

```bash
python3 experiments/blackhat_gt/extract_dataset.py
python3 experiments/blackhat_gt/optimize_blackhat.py
```

## 2026-12-09 퍼즐 매트 bag 재학습 (`experiments/blackhat_gt_mat/`)

같은 다중시점 GT 방법을 2026-12-09 매트 주행 bag 6개에 다시 적용했다. 바뀐 점: 카메라 모델 `calib_real_1209_mat.yaml`(요 +1.72° 포함), bag 로더 `rosbag2_py`, 기준선 = 그날 로봇 설정 `overlay_blackhat_tuned`(36 / 0.18), 정밀도 규칙 = val에서 기준선 대비 0.3 %p 넘게 떨어지면 탈락.

- 분할: train `p5_pp7_12, 14, 16` (321 키프레임) / val `p5_pp7_13` (99) / test `P6_04, p5_pp7_15` (204). test는 선택 뒤 한 번만 평가.
- val 선택 결과 → [`overlay_blackhat_mat1209.yaml`](../src/line_follower/config/overlay_blackhat_mat1209.yaml): `bh_edge_fill 1, bh_min 26, bh_rel 0.21, shade_ratio 3.0, board_margin_cm 1.5, board_min_inside 0.15` (kernel 9, thin_open 3 그대로).
- 아래 숫자는 평가기 근사가 아니라 bag 원본 프레임에 런타임 `RulePerception.process()`를 그대로 돌린 값 (`e2e_runtime_check.py`).

| test (P6_04 + p5_pp7_15) | P | R | F1 | 원거리 P | 원거리 R | 오검출 px/프레임 |
|---|---|---|---|---|---|---|
| 이전 기본 (30 / 0.25) | 0.9816 | 0.8396 | 0.9050 | 0.979 | 0.766 | 6.3 |
| 기준선 `overlay_blackhat_tuned` | 0.9826 | 0.8548 | 0.9143 | 0.983 | 0.790 | 6.0 |
| **`overlay_blackhat_mat1209`** | **0.9825** | **0.8822** | **0.9296** | 0.971 | **0.829** | 6.3 |

- 두 test bag 모두 F1 상승(P6_04 0.903 → 0.918, p5_pp7_15 0.926 → 0.941), 정밀도 같음.
- 남은 위험: 원거리 정밀도 −1.2 %p. 늘어난 오검출은 대부분 매트 밖(반짝이는 물체 테두리, 회색 바닥)이고, 매트가 시야의 25 % 미만이라 `board_mask`가 꺼진 프레임에서 나온다. 매트 위에서는 이음새 점 한두 개.
- GT 한계: P6_04 일부 프레임(매트 가장자리 반사체)에서 GT가 반사 무늬를 선으로 칠했다. 두 설정 모두 같은 손해.
- 비용: `shade_ratio`가 numpy 채도 계산 때문에 프레임당 +5.7 ms였다. `vision.saturation_u8`(룩업표, 비트 동일)과 shade 켠 상태에서도 ROI 경로 유지(`stage.py`, 14,511건 비트 동일)로 2.50 → 3.55 ms (x86 1스레드). Jetson 실측은 안 돌림.
- 실차 주행 비교는 안 돌림.

```bash
source /opt/ros/jazzy/setup.bash
python3 experiments/blackhat_gt_mat/extract_dataset.py      # ~/bags → ~/lf_field/blackhat_gt_mat/cache (git 밖)
python3 experiments/blackhat_gt_mat/optimize_blackhat.py    # → ~/lf_field/blackhat_gt_mat/results
python3 experiments/blackhat_gt_mat/e2e_runtime_check.py train val test
```
