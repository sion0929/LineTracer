# 인지 버전 이름표

> 정정(2026-11-26): 그동안 Isaac 주행·재생 결과의 '규칙 기반'을 V1-Near320&Far640으로 적었지만, 실제 설정은 `LF_X_FAR=0.85`와 기본 `rule.yaml`(먼 띠 없음, 640)이라 **V0-NearRule640**이다. DL 프로필도 먼 띠 없이 돌았다.

이름 규칙은 `V<번호>-<부품><해상도>-<학습 데이터>`다. 파일 이름에서는 `&` 대신 `+`를 쓴다(셸에서 `&`가 깨진다). 옛 파일 이름은 같은 폴더에 링크로만 남아 있다.

## 인지 파이프라인 (팀에 넘기는 단위)

| 버전 | 가까운 곳 | 먼 곳 | 상태 |
|---|---|---|---|
| V0-NearRule640 | 규칙 기반 임계값, 640×480 원본 | 없음 (BEV 0.85 m) | 2026-11-27까지 기본값. Isaac 공식 트랙 폐루프 19/20, Isaac 재생 평가의 '규칙 기반'도 이것 |
| V8-NearBlackhat640WideMap (보류) | V7 + 넓은 시야용 지도 갱신 규칙: 가까운 쪽 우선(`map_near_priority`, 여유 0) + 먼 선 확인(`map_far_confirm: 3`: 신뢰도 180 미만 선은 3프레임 연속 보여야 지도에 올라간다). 오버레이 `v8_map.yaml` | 없음 | 최종 노드 지도(검증 맵 9개, 무작위 조명): 재현율 0.898 → 0.984, 정밀도 0.951 → 0.983. 단일 노드 공식 트랙 13/13 완주(오버레이 10/10: 14.0/14, 랩 66.34 s + 기본값 3/3). **4노드 모드에서 5/8**(V7 같은 조건 5/5, 번갈아 짝 비교, Fisher p = 0.23): 멈춘 3회 모두 직각 코너(3.45 m ×2, 8.74 m)에서 제자리 맴돌기, 다시 만든 지도에는 구멍이 없다 → 원인 조사 전까지 기본값으로 쓰지 않는다 |
| **V7-NearBlackhat640Wide** | V6 + 블랙햇 선 판정(`rule.method: blackhat`: 주변 바닥을 닫힘 연산으로 추정해 그보다 30 이상·25 % 이상 어두운 칸) + 넓은 시야(앞 1.3 m, 좌우 ±0.8 m, `vision.py` 기본값) | 없음 | **지금 기본값**. 공식 트랙 폐루프: 오버레이 10/10(14.0/14, 랩 66.08 s), 기본값만으로 10/10(14.0/14, 랩 66.34 s), 스모크 1회 3.46 m 정지 — 합계 20/21. V6는 67.13 s. 검증 맵 프레임 정밀도/재현율 0.936/0.927 → 0.990/0.991, 밝아질 때(감마 0.6) 재현율 0.45 → 0.97. Jetson ROS 경로 콜백 p95 19.5–20.9 ms, 드롭 2.2–3.6 %. 제어 실험: 급회전 제자리(`sharp_turn_v 0`)는 첫 직각 코너 이탈 4/5, 바로 제자리 탐색(`search_creep 0`)은 5/10·2/10 → 기본값은 예전 제어 |
| V6-NearRule640MapSync | V5 + 영상 시각 방향 동기화를 **지도에만** (`pose_sync_imu: true`, `pose_sync_odom: false`) | 없음 | 2026-11-27 기본값(V7로 대체). 공식 트랙 폐루프(이 설정) 10/10, 2 cm 이하 13.8/14, S11 1.83–1.98 cm(10회 모두 2 cm 이하), 평균 랩 67.13 s. 노드 지도 정밀도(한 번이라도 올라간 칸) 0.76 → 0.97–0.99, 정답 선까지 평균 거리 1.36 → 0.71–0.81 cm. 같은 동기화를 제어 자세에도 걸면(`pose_sync_odom: true`) S11이 20/20회 2 cm를 넘었다 |
| V5-NearRule640Slope36 | V4 + 경사·내리막 0.36 m (`x_far_slope: 0.36`) | 없음 | 2026-11-27 기본값(V6로 대체). 0.36은 판단용 V3 로그(decoy 학습 맵 0000–0049로 고르고 0050–0099로 확인, 오프라인)로 골랐고, 시험 맵 15개(Isaac 재생)로 한 번 확인: 정상 평지 0.945 → 0.999 (15/15), 전체 0.986 → 0.989 (13/15), 재현율 같음. 공식 트랙 폐루프 9/10, 2 cm 이하 13.5/14 |
| 동기화 전체판 (지도 + 제어 자세) | V5 + `pose_sync_imu` (`pose_sync_odom: true`) (+ `rule.max_width_m: 0.05`) | 없음 | **채택 안 함.** 노드 지도 정밀도 0.76 → 0.97, 폐루프 완주 10/10(폭 필터 없이) / 9/10(폭 필터). 하지만 지금 제어로 S11 추종 오차가 20/20회 2 cm 초과(2.15–2.20 cm), 2 cm 이하 13.0/14 · 12.2/14. 지도만 동기화하는 변형으로 원인 분리 중. 폭 필터는 무작위 조명 시험 맵 전체 0.981 → 0.989지만 8/15맵만 개선(근거 약함) |
| V4-NearRule640HillMem | V3 + 언덕 위치 기억: 한 번 오른 언덕 자리에 평지에서 본 선을 쓰지 않음(경사로 옆선·그림자 차단) | 없음 | 2026-11-27 기본값(V5-NearRule640Slope36로 대체). 시험 맵 15개: 오르막 0.640 → 0.801, 정상 평지 0.826 → 0.946, 내리막 0.660 → 0.990 (15/15맵). 공식 트랙 폐루프 9/10 (정지 1회는 이 기능과 무관: 지운 선 칸 0) |
| V3-NearRule640Hill | V0 + 언덕 시야: 경사에서 0.40 m까지만(`x_far_slope`, 평지 흔들림은 V0처럼 0.50 m), 정상 평지는 원래 범위 + 대칭 언덕 높이 모델 | 없음 | 2026-11-27 기본값(V4로 대체). 시험 맵 15개 정상 평지 정밀도 0.672 → 0.826 (15/15맵), 공식 트랙 폐루프 10/10 |
| V1-Near320&Far640 | 규칙 기반, 320×240 | V2-Far640-Gz, 640 원본의 지평선 띠 | 듀얼 해상도(`near_scale 0.5`, `far_band`, `LF_X_FAR=1.3`). Jetson 30 Hz 확인. Isaac에서는 아직 평가 안 함 |
| V2-NearDL320&Far640 | V4-NearB320-Isaac (선 분할 + 깊이) | V4-Far640-Isaac | Isaac 재생 평가로 V1과 비교 중 |
| V2-NearDL320&Far640-TRT16 | 위와 같음, TensorRT FP16 엔진 | 위와 같음, TensorRT FP16 엔진 | Jetson 배포용 |

## 모델

### 가까운 곳: 선 분할 + 깊이 (입력 320×240)

| 이름 | 옛 이름 | 학습 데이터 | 검증 선 IoU |
|---|---|---|---|
| V0-NearS320-Gz | seg_depth_t4_small | Gazebo | – |
| V1-NearS320-Gz | seg_depth_v4_small | Gazebo | – |
| V1-NearB320-Gz | seg_depth_v4_base | Gazebo | – |
| V1-NearB320FarDepth-Gz | seg_depth_t1_far | Gazebo, 먼 깊이 가중 | – |
| V2-NearS320-Isaac | near_v4s_isaac | Isaac 1라운드 | – |
| V3-NearS320-Isaac | near_v4s_r3 | Isaac 3라운드 | 0.933 (2라운드 small 0.929) |
| V2-NearB320-Isaac | near_v4b_isaac | Isaac 1라운드 | – |
| V3-NearB320-Isaac | near_v4b_isaac_r2 | Isaac 2라운드 | 0.935 |
| V4-NearB320-Isaac | near_v4b_isaac_r3 | Isaac 3라운드 (맵 286개 + 기존) | 0.939 |
| V5-NearB320-Isaac | near_v4b_r4 | Isaac 4라운드 (맵 488개 + 기존, 학습 프레임 24,484) | 0.943 (깊이 MAE 0.36 cm) |
| V6-NearB320FP-Isaac | near_b_fp3 | V5에서 오검출 억제 학습(--fp-weight 3 --boundary-band 3) | 0.947 (정밀도 0.980, 재현율 0.965, 깊이 MAE 0.31 cm) — Isaac 재생 지도 정밀도 0.882 (V4 close 0.890보다 낮음, 9맵 중 2맵 우세) → 지도 기준 미채택 |

| V7-NearB320FPRobust-Isaac | near_b_fp3 + 밝기 증강 | V6 모델에 밝기·감마·비네팅 증강(`train_near.py --photometric`)을 더함. 블랙햇 결과를 거르는 관문(`V6-NearRule640MapSync-blackhat-gateV7.yaml`, `perception: hybrid`)용 | 오프라인 비네팅 프레임 정밀도 0.931 → 0.998(관문 적용). Jetson 드롭 2.8–9.7 % → 보류. FP16 변환본(`.fp16.onnx`)은 Jetson 엔진 빌드용으로 로컬에만 둔다 |

모델 번호(V2–V7-Near…-Isaac)는 학습 라운드 번호라서 인지 파이프라인 버전 번호(위 표)와 따로 간다. 예: 모델 V7-NearB320FPRobust와 파이프라인 V7-NearBlackhat640Wide는 관계가 없다.

S는 small, B는 base다.

### 먼 곳: 지평선 띠 (640 원본에서 64행, 열은 절반으로 줄여 64×320 입력)

| 이름 | 옛 이름 | 학습 데이터 |
|---|---|---|
| V1-Far640-Gz | farband_w16 | Gazebo (폭 640 그대로) |
| V2-Far640-Gz | farband_w8h2 | Gazebo 평지 |
| V3-Far640Hill-Gz | farband_w8h2_hill | Gazebo 평지 + 언덕 |
| V4-Far640-Isaac | farband_isaac | Isaac 포함 (선택 지표 0.884) |
| V4-Far640Wide-Isaac | farband_isaac_w12 | Isaac 포함, 폭 12 (0.890, 느려서 미채택) |
| V5-Far640-Isaac | isaac_w8h2_r2 | Isaac 맵 312개 포함 (선택 지표 0.922, 검증 맵 구성이 V4와 달라 직접 비교 불가) |

### 선 복원 (로봇 주변 지도 128×128)

| 이름 | 옛 이름 |
|---|---|
| V1-Restore128 | restore_r1, r1_w16 |
| V2-Restore128 | restore_r2, r2_w24 |
| V3-Restore128 | restore_r3 |
| V4-Restore128 | restore_r4 |

## TensorRT 엔진

엔진은 장치마다 따로 만든다. Jetson에서 ONNX 옆에 같은 이름으로 만든다. 노드는 `.onnx` 경로를 받으면 옆의 `.engine`을 자동으로 쓴다(`trt_runner.resolve_model`, 끄려면 `LF_NO_TRT=1`).

```bash
# Jetson의 TensorRT 11에는 --fp16 플래그가 없다. FP16 그래프(입출력은 float32 유지)로 변환한 뒤 빌드한다.
trtexec --onnx=V4-NearB320-Isaac.fp16.onnx --saveEngine=V4-NearB320-Isaac.engine
```

PC 검증 결과는 다음과 같다(Isaac 검증 프레임 20장, OpenCV DNN 출력 대비).

| 모델 | FP32 엔진 | FP16 엔진 |
|---|---|---|
| V4-NearB320-Isaac | 마스크 IoU 0.9995, 깊이 차 0.002 cm | 마스크 IoU 0.9986, 깊이 차 0.012 cm |
| V4-Far640-Isaac | 마스크 IoU 0.9992 | 마스크 IoU 0.9988 |

## Isaac 비교용 설정 오버레이 (`experiments/isaac/params/`)

비교 실험은 `rule.yaml` 위에 이 파일들을 덮어 돌린다(명령행 `-p`는 rule.yaml 키를 못 바꾼다, `AGENTS.md` R7). 이름은 `<인지 버전>-<바꾼 것>`이다.

| 파일 | 바꾼 것 | 결과 (2026-11-27) |
|---|---|---|
| `rule.yaml` | 지금 기본값 (V7-NearBlackhat640Wide, 시야는 `vision.py`) | V0 시절 공식 트랙 폐루프 10/10 + 9/10 |
| `V0-NearRule640-width5.yaml` | `rule.max_width_m: 0.05` (그림자 덩어리 제거) | 새 맵 오프라인 정밀도 0.909 → 0.996, 폐루프 9/10 |
| `V0-NearRule640-logodds.yaml` | `map_mode: logodds` | 폐루프 9/10 |
| `V0-NearRule640-width5-logodds.yaml` | 위 둘 다 | 폐루프 6/10. 판단 팀용 인지 로그 100개는 이 설정 |
| `V0-NearRule640-freeze15/35.yaml` | 지나간 공간 고정 (반경 0.15 / 0.35 m) | 재생 지도 정밀도 0.961 → 0.978 (0.35) |
| `V0-NearRule640-DeckFull.yaml` | 언덕 정상 평지에서 원래 범위 (`deck_xfar: 0`) | 나빠짐: 언덕 맵 16개 전체 정밀도 0.949 → 0.884, 0/16맵 우세. 내리막 너머 선이 가깝게 찍힘 |
| `V4-NearRule640HillMem-slope36.yaml` | V4 + 경사·내리막 0.36 m | 시험 맵 15개: 정상 평지 0.945 → 0.999 (15/15), 전체 0.986 → 0.989 (13/15), 재현율 같음. 공식 트랙 폐루프 9/10 (V4 9/10), 2 cm 이하 구간 13.5/14 |
| `V4-NearRule640HillMem-slope36-posesync.yaml` | 위 + 영상 시각 방향을 IMU 기록에서 (`pose_sync_imu`) | 공식 트랙 폐루프 10/10, 노드 지도 정밀도 0.76 → 0.97, 평균 거리 1.36 → 0.81 cm. 더미 제어 추종 오차는 S11 2.20 cm로 커짐(제어 재튜닝 필요) |
| `V0-NearRule640-DeckProfile.yaml` | 위 + 선 폭으로 앞 지면 높이 추정 (`terrain_bend_z: 0.01`) | 나빠짐 (8맵 중간 집계 전체 −0.10, 평지도 −0.09). 중단 |
| `V0-NearRule640-Slope40DeckProfile.yaml` | 위 + 경사에서 0.40 m까지만 (`x_far_unsteady: 0.40`) | 안 돌림 (DeckProfile이 평지를 해쳐 비교 의미 없음) |
| `V0-NearRule640-DeckSym.yaml` | 정상 평지에서 원래 범위 + 대칭 언덕 가정으로 앞 지면 높이 계산 (`deck_model: symmetric`, `perception/slope.py`) | 첫 구현: 9맵 중간 집계 전체 −0.006(거의 같음). 경사를 평균으로 재서 6.3°(실제 7.8°), 가장자리를 21 cm 멀게 잡음 → 고침 |
| `V0-NearRule640-DeckSym2.yaml` | 위와 같고 경사·가장자리 추정 고침 (90번째 백분위 경사, 오른 높이 ÷ tan, 지연 보정) | 언덕 맵 16개(공식 포함): 전체 정밀도 V0와 같음(−0.001), 내리막 +0.022 (15/16맵). 정상 평지를 원래 범위로 봐도 손해 없음 |
| `V0-NearRule640-Slope40DeckSym2.yaml` | 위 + 경사·흔들림에서 0.40 m까지만 (`x_far_unsteady: 0.40`) | **언덕 맵 16개 최고**: 정상 평지 정밀도 0.807 → 0.897 (+0.096, 15/16맵), 내리막 +0.013 (16/16), 전체 +0.005 (14/16). 공식 트랙 폐루프 10/10 (V0 9/10), 2 cm 이하 구간 14.0/14 (V0 13.3) |
| `V3-NearRule640Hill.yaml` | 기본값과 같음 (`x_far_slope: 0.40`, `deck_model: symmetric`). 흔들림 범위를 경사 범위와 분리 | 공식 트랙 폐루프 8/10 (실패 2회 모두 12.6 m 교차, 언덕과 무관한 곳), S2 내리막 0.23 cm (V0 0.28) |
| `H1-RuleGatedByV4.yaml` | 규칙 결과를 DL V4로 거름 (`perception: hybrid`) | 오프라인 정밀도 0.998 |
| `V4-NearB320close-*.yaml`, `V5-…`, `V6-…` | 학습 모델 인지 | 폐루프 3/10 (V4 + logodds) |

옛 파일 `V1-Near320+Far640-freeze15/35.yaml`은 실제로 V0 설정이라 `V0-NearRule640-freeze15/35.yaml`로 이름을 바꿨다.

## 지도 갱신 규칙 실험 (넓은 시야, 2026-11-27)

| 규칙 | 최종 지도 커버리지 | 최종 지도 정밀도 | 공식 트랙 폐루프 |
|---|---|---|---|
| 좁은 시야, 최근 관측이 덮어씀 (V6) | 0.940 | 0.993 | 10/10 |
| 넓은 시야, 최근 관측이 덮어씀 (**V7 기본값**) | 0.898 | 0.951 | 10/10, 14.0/14, 66.34 s |
| 넓은 시야 + 근거리 우선 (`map_near_priority`, 여유 0) | **0.986** | 0.972 | 10/10, 13.9/14 (1회 첫 직각 코너에서 13.7 s 지연) |
| + 같은 거리면 선 우선 (`map_near_erase` 5–30) | 0.986–0.988 | 0.940–0.881 | 안 돌림 (정밀도 하락) |

검증 맵 9개, 무작위 조명, 정답 경로 재생 로그로 최종 지도를 다시 쌓아 잼(`experiments/results/lead/coverage_val`). 근거리 우선은 먼 곳에서 잘못 본 칸을 가까이서 다시 보면 고치고, 가까이서 본 선은 먼 곳 오검출이 지우지 못하게 한다. 남은 정밀도 손실은 로봇이 가까이 가지 않는 먼 오검출이다. 공식 트랙 첫 직각 코너(약 3.4 m)에서 먼 곳으로만 본 선 조각이 마지막 먼 관측에 지워져 생긴 5 cm 틈에서 로봇이 도는 경우가 있다(여러 설정 공통, 판단 쪽 연결 문제).
