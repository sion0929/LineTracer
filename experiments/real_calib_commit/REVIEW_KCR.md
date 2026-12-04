# KCR2 — 12-05 실측 보정을 실차 기본으로: 검토 (2026-12-05)

## 결론

**push 가능(막음 0).** 값·범위·런치·런타임·시험·벤치·그림은 모두 확인했고, 시뮬 기본도
바뀌지 않았다. 아래 "고치면 좋음" 3건은 막는 것이 아니다(문서 한 단어, 시험 상수 고정,
yaml 주석 프레임 수). 다른 작업자의 미추적 `experiments/hill_roi/PR_BODY_draft.md`가 아직
"12-04 유지, 12-05 넣지 않음"이라고 적고 있어 PR 본문 작성자는 맞춰야 한다(그 파일은 건드리지
않았다).

검토에 쓴 확인 스크립트(모두 이 커밋에 들어간다):

- `experiments/real_calib_commit/kcr_values.py` — yaml·ost.yaml·피치 계산·vision 로드 대조
- `experiments/real_calib_commit/kcr_launch_check.py` — robot.launch.py 인자 조합(ROS 없이 스텁)
- `experiments/real_calib_commit/kcr_synth_roundtrip.py` — 합성 20 cm 격자 영상→BEV 왕복
- `experiments/real_calib_commit/kcr_remeasure.py` — KC2 표의 두 칸 재측정

## 1) 값 — 문제 없음

`src/line_follower/config/calib_real_1205.yaml:25-32` 이 지시값과 글자 단위로 같다.

| 키 | yaml | 지시값 | 근거 |
|---|---|---|---|
| fx | 499.60165 | 499.60165 | `in_calib/in/calib_20261205/ost.yaml` camera_matrix[0] |
| cx | 318.08724 | 318.08724 | ost camera_matrix[2] |
| cy | 250.93945 | 250.93945 | ost camera_matrix[5] |
| dist | [0.150301, -0.263672, -0.000922, 0.001680, 0.0] | 같음 | ost distortion_coefficients |
| cam_h | 0.1141 | 0.1141 | RESULT_KS2 3절 / ground_pose |
| cam_x | 0.080 | 0.080 | 기계 실측 |
| roll | -0.006789 | -0.006789 | RESULT.md 6절(-0.389°) |
| pitch | 0.011877 | 0.011877 | 1.0715° − 0.391° |

- **피치 재계산:** (1.0715 − 0.391) = 0.6805°, `radians(0.6805)` = 0.011876966 rad. yaml은
  0.011877로 반올림했고 차이는 3.4e-8 rad(2e-6도)로 무시할 수 있다. `kcr_values.py` → PASS.
- **부호:** `ground_pose.py`의 depression은 `+ = 아래를 봄`이고 자료의 40 cm 자리 값은
  −1.0715°다. `vision.MOUNT_PITCH`는 `positive = nose up`(`vision.py:21`)이므로
  `pitch = −depression = +1.0715°`가 바닥 기준 카메라 각이다. 런타임은 `body pitch + MOUNT_PITCH`
  이므로 `1.0715 − 0.391 = 0.6805°`를 넣는 것이 맞다(`node_core.py:343-368`). 부호·변환 모두 맞다.
- **vision이 읽는 키:** `vision.py:39-62`가 fx, cx, cy, cam_h, cam_x, pitch, roll, dist를 모두
  읽는다. 새 yaml의 활성 키는 이 여덟 개뿐이고, `fy`·`cx`·`cy`는 주석에만 있다(키 아님).
- **못 읽는 키:** `vision.py`는 `.get()`만 쓰고 모르는 키를 검증하지 않는다. 즉 오타 키는
  조용히 무시된다(런타임 코드의 일반 성질, 이번 yaml에는 해당 없음). KC2 지시대로 코드는
  고치지 않았고, 이번 yaml은 모든 키가 실제로 읽힌다.
- **고치면 좋음(작음):** yaml 주석은 바닥 자세를 "126 frames"라 하는데
  `in_calib/RESULT.md:162`는 40 cm 자리 **n=129**다. 중앙값(높이 0.1141, dep −1.0715, roll
  −0.389)은 같으므로 수치 결론에는 영향이 없다. 프레임 수 표기만 다르다.

## 2) 범위 — 문제 없음

`git diff b5e728d0 HEAD -- src/`는 다음뿐이다: `robot.launch.py` 기본값·주석,
`calib_real_1205.yaml`(새 파일), `calib_real_1204.yaml` 머리 주석 1줄, `real_board_a.yaml`
머리 주석, `test_real_calib_default.py`(새 시험). 시뮬 런치·`competition.yaml`·`rule.yaml`·
`robot.yaml`·`vision.py`·perception 코드는 바뀌지 않았다.

- **모듈 상수 독립 비교:** `git show b5e728d0:src/line_follower/line_follower/vision.py`를
  `tmp_kcr/`에 꺼내 별도 모듈로 로드하고, 보정 환경 변수 없이 현재 `vision.py`와 비교했다.
  FX 530.4699390699128, CX 319.5, CY 239.5, CAM_H 0.103, CAM_X 0.076, MOUNT_PITCH 0.0,
  MOUNT_ROLL 0.0, DIST [], X_NEAR 0.31, X_FAR 1.3, Y_HALF 0.8, HFOV 1.085595, RES 0.005,
  VIEW_ERODE 7 — **전부 MATCH**.
- **G1 지도 해시(다시 실행):** `v4_221725 3b3842b3a7959a0d`, `fwd_222546 9dcab5873f6a4bab`,
  `rev_224028 7da1a39027cce977`, `fwd_230704 029d999e9b5cfa6f`, `teleop_192753 ab554aedfd93b7b9`
  — **5/5 동일**(선·유효 일치율 1.0, 지도 IoU 1.0).
- **G4 마스크 해시(다시 실행):** AB `cae0e73ca581dec6`(503프레임, 조각 2.107),
  BA `4d00da8c49023082`(457프레임, 조각 1.672) — **2/2 동일**. RESULT_KC 값과 같다.

## 3) 런치 — 문제 없음

`kcr_launch_check.py`가 launch/ament를 스텁으로 두고 실제 `robot.launch.py`의 `_nodes()`를
호출한 결과:

| 인자 | 결과 |
|---|---|
| 없음 | LF_CAMERA_CALIB=…/config/calib_real_1205.yaml, LF_X_NEAR=0.350 |
| `camera_calib:=calib_real_1204.yaml` | …/config/calib_real_1204.yaml |
| `camera_calib:=''` | LF_CAMERA_CALIB을 설정하지 않음(환경 그대로) |
| `x_near:=''` | LF_X_NEAR을 설정하지 않음 |
| `camera_calib:=no_such_file.yaml` | FileNotFoundError로 멈춤(기본으로 떨어지지 않음) |

- `setup.py`는 `glob('config/*.yaml')`로 새 yaml도 설치한다.
- 시뮬 런치 `line_follower.launch.py`·`split.launch.py`에는 `camera_calib` 문자열이 없다.
- **Jetson 커밋 안 된 수정:** `in_jetson_tree_state.txt`의 `robot.launch.py` diff를
  `tmp_kcr/jetson_robot_launch.patch`로 꺼내 현재 HEAD에 `git apply --check` → **통과**.
  x_near description 줄과 camera/sensor_id 줄을 바꾸지 않아 문맥이 유지된다.
- launch 3개와 측정 스크립트 `py_compile` 통과.

## 4) 런타임 조건 — 문제 없음

- **호출 순서:** 카메라 콜백 `perception/stage.py:115-116`이 `vision.undistort`로 **전체
  640×480**을 먼저 보정하고(회색은 항상), `:123`에서 `pitch_at`,
  `:145`에서 `perception.process(bgr, gray, pitch_cam, x_far)`로 넘긴다. 선 검출은
  `perception/rule.py:19`의 `line_mask_blackhat(gray, …)` → `vision.bev_roi`가 undistort된
  영상에서 ROI를 잘라 BEV를 만든다. `vision.undistort`(`vision.py:73-84`)는 전체 영상용
  K(FX, CX, CY)와 dist로 맵을 만들고, ROI 자르기는 그 뒤의 단순 크롭이라 잘라낸 영역에
  전체 영상용 맵을 잘못 쓰는 곳이 없다. `ground_to_image`도 전체 영상 주점 CX/CY를 그대로 쓴다.
- **합성 왕복:** 새 보정으로 바닥 20 cm 격자를 왜곡 포함 영상으로 그려(2 cm 폭, 3× 슈퍼샘플
  후 640×480), 런타임 `undistort → line_mask_blackhat`(ROI 켬)에 넣었다.
  `kcr_synth_roundtrip.py` → 가로 격자 간격 **20.00/20.00/20.00/20.00 cm**, 세로
  **20.00/20.50/20.00/20.00 cm**. 격자 주기 적합은 x **20.00 cm**, y **20.15 cm**로
  20.0±0.3 안이다. 칸당 5 mm 양자화 때문에 한 구간만 20.5로 보인다(영상→바닥 왕복 일관성 확인).
- **KC2 표 두 칸 재측정:** `kcr_remeasure.py`(같은 읽기 전용 캐시, 새 yaml, 런타임 피치)
  → T2 BEV 0.8–1.0 m **20.50 cm**(n=29), 세로 이음매 가로 간격 0.8–1.0 m **20.41 cm**(n=151).
  RESULT_KC의 20.5 / 20.41과 같다. 1회 실행 = **미확인**.

## 5) 문서 — 문제 없음(단, 금지 용어 1건)

- `docs/REAL_ROBOT_SETUP.md:79-90` 표의 값이 yaml과 같다(fx 499.60165, cx 318.08724,
  cy 250.93945, dist 5개, 0.1141, 0.080, 1.0715°, 0.391°, 0.011877 rad = 0.6805°,
  −0.006789 rad = −0.389°).
- `docs/REAL_ROBOT_SETUP.md:92`에 "장착 피치는 바닥에서 잰 각(1.0715도)에서 서 있을 때 차체
  기울기(0.391도)를 뺀 값이다 — 주행 중에는 IMU가 잰 차체 기울기를 코드가 다시 더하기
  때문이다."가 있다.
- 배경(미리 정한 기준으로는 "넣지 말 것", 먼 폭 2.30/2.45/2.08이 2.0±0.2를 벗어남, 독립 검토가
  지표 치우침으로 봄(추정), 오너가 기본으로 정함)과 수치 표가 숨김 없이 있다.
- 되돌리는 명령(`camera_calib:=calib_real_1204.yaml`)과 현장 5분 확인법(세로 20.0±0.5 cm,
  1.0 m 표시 1.00±0.03 m, 벗어나면 12-04로)이 있다.
- 로컬 절대 경로·메일·사람 이름은 새 문서에 없다. yaml·launch 주석은 영어다.
- **고치면 좋음:** `docs/REAL_ROBOT_SETUP.md:114`에 금지 용어("테이프")가 남아 있다
  ("선은 테이프가 아니라 …"). "선은 칠한 폭 2 cm 선을 기준으로 봅니다"로 고치면 된다.
  (기존 `docs/REAL_BOARD_TRIAL.md`의 옛 줄에도 같은 단어가 있으나 이번 변경 밖이다.)
- **조정:** 미추적 `experiments/hill_roi/PR_BODY_draft.md:63`은 아직 "12-04 유지, 12-05 넣지
  않음"이라고 적는다. 이 PR 본문은 다른 작업자 것이므로 건드리지 않았고, push 전에 맞춰야 한다.

## 6) 시험 — 문제 없음(상수 고정은 고치면 좋음)

- `PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test` →
  **222 passed, 6 skipped**(24.1 s). 기존 217 + 새 시험 5.
- 새 시험은 새 yaml을 `LF_CAMERA_CALIB`로 읽혀 vision의 FX·CX·CY·CAM_H·CAM_X·MOUNT_PITCH·
  MOUNT_ROLL·dist가 yaml과 같은지, 보정 없을 때 시뮬 기본값이 b5와 같은지, launch 기본값,
  시뮬 런치 미설정, 1204 잔존을 확인한다. **vision이 키를 안 읽으면 실패**하므로 읽기 회귀는 잡는다.
- **고치면 좋음:** `test_new_calibration_yaml_matches_vision`은 기대값을 **같은 yaml**에서 읽는다.
  yaml 사본에서 fx를 500.0으로 바꾸고 그 사본을 `LF_CAMERA_CALIB`로 주면 vision도 500.0을 읽어
  시험이 **통과**한다(직접 확인). 즉 "yaml 값이 정해진 실측값인지"는 고정하지 않는다. 이번
  검토에서는 `kcr_values.py`가 상수를 직접 대조해 PASS를 확인했다. 시험에 실측 상수를 박아 두면
  더 강해진다.

## 7) bench_undistort.py — 문제 없음

- import는 `time`, `numpy`, `cv2`뿐이다. ROS·카메라·저장소 코드 import 없음, 파일 쓰기 없음,
  인자 없음.
- 3회 실행: 벽시계 **0.44–0.46 s**, remap 중앙값 **0.249–0.278 ms**, p95 **0.404–0.420 ms**
  (전체 640×480, 1000회). 10초 안에 끝난다.
- 런타임과 같은 연산이다: `cv2.initUndistortRectifyMap(K, dist, None, K, (640,480), CV_16SC2)` +
  `cv2.remap(..., INTER_LINEAR)`, ROI 자르기 전 전체 프레임. `vision.undistort`와 같다.

## 8) 그림 — 문제 없음

- `fig_kc_runtime.png`: **67,889 bytes**(512 KB 이하), 1170×468 RGBA, PNG 텍스트 청크 없음
  (`Image.info` 빈 dict). `make_fig_kc.py`는 수치 배열만 그리며 카메라 프레임을 읽지 않는다
  (카메라 영상 없음, 로컬 경로 없음). 값은 RESULT_KC 표와 같다(가로 20.5/20.0/20.5/20.5,
  세로 19.28/20.40/20.41/20.27, 12-04 값과 20 cm 기준선·±0.5 cm 띠).

## 실차에서 처음 띄울 때 로그로 볼 세 줄

1. `settings: … calib=…/config/calib_real_1205.yaml mount_pitch=0.0119 mount_roll=-0.0068 cam_h=0.1141 fx=499.6 dist=0.1503,-0.2637,-0.0009,0.0017,0.0000 x_far=1.3 y_half=0.8 x_near=0.35 …`
   — calib 이름, mount_pitch 0.0119, fx 499.6, dist 5개, x_near 0.35.
2. 같은 `settings:` 줄의 `camera_pitch_source=lowpass rest_pitch_auto=True … code=<hash>`
   — 자동 정지 피치가 켜져 있고 코드 해시가 이 커밋인지.
3. 20초 대기 뒤 첫 이동 때 `rest pitch 0.xxx deg (std …) from … IMU samples (default 0.33)`
   — 0.3–0.6도 무리(기준 0.391도)인지. 현장 확인은 세로 20.0±0.5 cm, 1.0 m 표시
   1.00±0.03 m.

## 되돌리는 법

`ros2 launch line_follower robot.launch.py camera_calib:=calib_real_1204.yaml`
(환경 그대로: `camera_calib:=''`). 두 파일 모두 저장소에 남아 있다.
