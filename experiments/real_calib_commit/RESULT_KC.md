# KC2 — 12-05 실측 카메라 보정을 실차 기본으로 (2026-12-05)

## 결론 세 줄

1. **실차 기본을 바꿨다.** `robot.launch.py`가 인자 없이 `calib_real_1205.yaml`(fx 499.60165,
   cx 318.08724, cy 250.93945, dist 5개, cam_h 0.1141, cam_x 0.080, pitch 0.011877, roll
   −0.006789)과 `x_near 0.350`을 쓴다. `calib_real_1204.yaml`은 지우지 않고 머리 주석 한 줄만
   더했다. `camera_calib:=''`은 예전처럼 환경을 그대로 둔다(코드 확인).
2. **런타임 조건과 잰 조건이 같다.** 런타임은 프레임마다 `vision.undistort`로 전체 640×480을
   왜곡 보정한 뒤(코드 `perception/stage.py:116`) ROI를 잘라 BEV를 만든다. undistort는
   `FX/CX/CY`와 dist로 만든 K를 새 카메라 행렬로도 그대로 써서 주점이 유지되고, BEV·ROI는
   `ground_to_image`가 `CAM_X/CAM_H/CX/CY/FX`와 `MOUNT_ROLL`을 쓴다(`vision.py:73-105,129-181`).
   카메라 피치는 `node_core.pitch_at`의 `pitch_f + MOUNT_PITCH`(`node_core.py:343-368`)로,
   KS2·KS3의 런타임 조건과 같은 식이다. **왜곡 보정은 런타임에서 빠져 있지 않고 ROI와도
   어긋나지 않는다.**
3. **시뮬 기본은 그대로다.** `line_follower.launch.py`, `split.launch.py`, `competition.yaml`,
   `rule.yaml`, `robot.yaml`은 건드리지 않았다. `git diff b5e728d0 -- src/`는 아래 파일만
   바꾼다. 확인: pytest 222 passed/6 skipped, G1 지도 해시 5/5, G4 마스크 해시 2/2.

## 바꾼 파일

| 파일 | 바뀐 곳 |
|---|---|
| `src/line_follower/config/calib_real_1205.yaml` | 새 파일. 12-05 실측값과 출처·재는 방법·되돌리는 법 주석 |
| `src/line_follower/config/calib_real_1204.yaml` | 머리 주석 1줄(1205가 기본, 되돌리기용)만. 값 그대로 |
| `src/line_follower/launch/robot.launch.py` | 머리 사용법, `camera_calib` 기본 `calib_real_1205.yaml`(`:124`), `x_near` 기본 `0.350`(`:126`), `_nodes` 주석. x_near description 줄과 camera·sensor_id 줄은 글자 그대로 유지 |
| `src/line_follower/config/real_board_a.yaml` | 머리 실행 예만 1205로 |
| `src/line_follower/test/test_real_calib_default.py` | 새 yaml→vision 값, 보정 없을 때 기본값 고정, launch 기본값, 시뮬 launch 미설정, 1204 잔존 |
| `docs/REAL_BOARD_TRIAL.md` | 실행 줄과 표를 새 기본으로 |
| `docs/REAL_ROBOT_SETUP.md` | 카메라 실측값 표, 검증 수치, 배경, 현장 5분 확인법 |

`git diff b5e728d0 -- src/`에 나오는 것은 위 `robot.launch.py`·새 yaml·1204 주석·
`real_board_a.yaml` 주석·새 시험뿐이다(새 파일 2개는 untracked라 diff --stat에는 안 보임).

## 3) 런타임 함수로 다시 잰 값 (실차 bag 재생)

bag은 `experiments/real_calib_commit/in_calib/in/bags/` 아래(읽기만)이고
`v4_20261204T221725`는 쓰지 않았다. `LF_CAMERA_CALIB`을 후보 yaml로, `LF_X_NEAR=0.350`,
`LF_X_FAR=1.3`, `LF_Y_HALF=0.8`로 두고 이 가지의 `vision` 모듈을 다시 불러 BEV를 만들었다.
피치는 그 프레임의 저역통과 IMU 몸체 피치 + `vision.MOUNT_PITCH`다. KS2·KS3의 원본 영상
검출기는 같은 카메라 값·같은 런타임 피치로 `in_calib`의 `ks3_lib`를 그대로 import해 썼다.
모든 값은 단일 실행 = **미확인**, 괄호 안은 구현 차이를 고려한 **추정** 이유.

### 새 기본(12-05)

| 지표 | 이번 런타임 경로 | KS2 (G 런타임) | KS3 (독립) | 0.3 cm 초과 |
|---|---|---|---|---|
| T1 이동 일관성 Δq [cm] | **+0.13** | +0.18 | −0.84(무리)/−1.99(사슬) | 없음 |
| T2 가로 이음매 0.4–0.6/0.6–0.8/0.8–1.0/1.0–1.2 [cm] (BEV) | **20.5/20.0/20.5/20.5** | 20.54/19.93/20.50/20.22 | — | 없음(최대 0.28) |
| T2 같은 구간 [cm] (원본 영상) | **19.95/20.43/19.50/20.49** | — | 19.95/20.43/19.50/20.49 | 없음 |
| 먼 폭 0.8–0.9/0.9–1.0/1.0–1.1 [cm] (BEV FWHM) | **2.30/2.45/2.15** | 2.30/2.45/2.08 | — | 없음(최대 0.07) |
| 먼 폭 같은 구간 [cm] (원본 50 % 가장자리) | **2.05/2.13/2.09** | — | 2.05/2.13/2.09 | 없음 |
| 세로 이음매 가로 간격 0.4–0.6/0.6–0.8/0.8–1.0/1.0–1.1 [cm] | **19.28/20.40/20.41/20.27** | — | 19.28/20.40/20.41/20.27 | 없음 |

### 12-04(A)를 같은 방법으로 나란히

| 지표 | 이번 런타임 경로(A) | KS2 (A 런타임) | KS3 (A) | 0.3 cm 초과 |
|---|---|---|---|---|
| T1 Δq [cm] | +2.45 | +3.06 | +1.50(무리)/+3.10(사슬) | **예 0.61** |
| T2 [cm] (BEV) | 19.0/19.0/19.5/19.0 | 19.20/18.50/19.40/19.28 | — | **예 0.50**(0.6–0.8) |
| T2 [cm] (원본 영상) | 20.12/19.23/18.76/19.13 | — | 20.12/19.23/18.76/19.13 | 없음 |
| 먼 폭 [cm] (BEV FWHM) | 2.02/2.07/2.01 | 2.01/2.03/1.97 | — | 없음(최대 0.04) |
| 먼 폭 [cm] (원본) | 1.88/1.91/1.86 | — | 1.84–1.91 | 없음 |
| 세로 이음매 [cm] | 18.99/19.43/18.89/19.00 | — | 18.99/19.43/18.89/19.00 | 없음 |

- **표시한 칸의 이유:** KS2의 `grid.py`(피크 문턱·격자 적합)가 이 가지에 없어, 이번에는 같은
  응답 프로파일 위에 다른 피크 선택(±6 cm 국소 최대, 최강의 20 % 이상)과 같은 격자 적합을
  새로 구현했다. A의 좁은 fx(541)에서 그 피크 선택이 KS2와 0.5 cm 안팎 다르게 잡힌다(추정).
  같은 피크 선택으로 잰 새 기본은 KS2와 0.3 cm 안에 들어오고, **KS3 원본 영상 경로는
  `ks3_lib`를 그대로 써서 모든 칸이 정확히 같다**.
- T2·T1·세로 이음매는 새 기본에서 20 cm에 붙고, A는 세로 이음매가 18.9 cm로 7 % 작다.
  먼 폭은 BEV FWHM이 2.30/2.45/2.15로 KS2와 같이 2.2 cm를 넘지만, 원본 50 % 가장자리로는
  2.05/2.13/2.09로 2.2 cm 안이다(KS3의 지표 편향 지적과 일치, 추정).

## 4) 왜곡 보정 비용 (이 PC, 640×480, 1000회)

런타임은 ROI를 자르기 전에 **전체 640×480**을 remap한다(`stage.py:116`, 회색은 항상).
한 파일 측정 스크립트 `experiments/real_calib_commit/bench_undistort.py`(numpy·cv2만, 인자·파일
없음, 10초 안)를 4번 돌렸다:

- remap 중앙값 **0.285–0.374 ms**, p95 **0.425–0.528 ms** (전체 프레임, 4회, 부하 의존 = 미확인)
- 참고로 같은 맵으로 640×160만 remap하면 중앙값 0.187 ms였지만, 런타임은 자르기 전에 전체
  프레임을 보정하므로 위 전체 프레임 값이 실제 비용이다.

## 5) Jetson 커밋 안 된 수정과 겹침

`in_jetson_tree_state.txt`의 `robot.launch.py` 패치를 `tmp/jetson_robot_launch.patch`로 꺼내
이 커밋 뒤의 파일에 `git apply --check` → **통과**. 패치는 flip_method 인자 추가와
turtlebot3_node 파라미터 두 곳을 건드리고, x_near description 줄을 문맥으로 쓴다. 이번 수정은
그 줄과 camera·sensor_id 줄을 한 글자도 바꾸지 않았고 기본값 줄만 바꿔 문맥이 유지된다.
실제 적용은 하지 않았다.

## 6) 확인 결과

- `PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test` →
  **222 passed, 6 skipped** (22.9 s).
- G1 지도 해시 재실행(`experiments/hill_roi/roi_dump.py`, 실차 bag 5개, 5,953프레임):
  `3b3842b3a7959a0d`, `9dcab5873f6a4bab`, `7da1a39027cce977`, `029d999e9b5cfa6f`,
  `ab554aedfd93b7b9` — b5e728d0 때 값과 **5/5 동일**.
- G4 마스크 해시 재실행(`experiments/hill_roi/official_roi.py`, 기본 rule.yaml):
  AB `cae0e73ca581dec6`(503프레임), BA `4d00da8c49023082`(457프레임) — **2/2 동일**.
- launch 파일 3개와 측정 스크립트 `py_compile` 통과.
- `setup.py`는 `glob('config/*.yaml')`로 config yaml 11개를 통째로 설치하므로 새 yaml도
  패키지 share에 들어간다.

## 7) 실차에서 확인할 것

시작 로그 `settings:` 줄에서 다음을 본다.

- `calib=.../config/calib_real_1205.yaml`
- `mount_pitch=0.0119` (rad)
- `fx=499.6`, `dist=[0.150301, -0.263672, -0.000922, 0.001680, 0.0]`
- `x_near=0.35`
- 20초 대기 뒤 `rest pitch …` 줄(서 있을 때 차체 기울기, 약 0.3–0.6도 무리)

그리고 `docs/REAL_ROBOT_SETUP.md` 4절의 현장 5분 확인법(차축 앞 1.0 m 가로 표시, 0.5–1.0 m
세로 두 줄 20 cm)으로 세로 간격 20.0±0.5 cm, 1.0 m 표시 1.00±0.03 m를 본다. 벗어나면
`camera_calib:=calib_real_1204.yaml`로 되돌린다.

## 8) 되돌리는 법

- 12-04 값으로: `ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1204.yaml x_near:=0.350`
- 보정을 전혀 쓰지 않고 환경 그대로: `camera_calib:='' x_near:=''` (`robot.launch.py:58-70`가
  빈 문자열이면 환경 변수를 설정하지 않는다)
- `x_far_flat`·`competition.yaml`·`robot.yaml`은 이번에 바꾸지 않았다.

## 실행 명령 (저장소 루트, 상대 경로)

```bash
# 런타임 경로 재측정 (실차 bag 캐시 재사용, 읽기 전용)
PYTHONPATH=src/line_follower nice -n 19 <python> experiments/real_calib_commit/runtime_measure.py

# 왜곡 보정 비용 (Jetson에서도 같은 파일)
nice -n 19 <python> experiments/real_calib_commit/bench_undistort.py

# 그림
nice -n 19 <python> experiments/real_calib_commit/make_fig_kc.py
```

중간 산출은 `experiments/real_calib_commit/tmp/`에만 두었고 git에 넣지 않는다.
