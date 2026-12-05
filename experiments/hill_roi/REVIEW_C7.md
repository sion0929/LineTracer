# 언덕 시야 축소 삭제 + ROI 잘라내기 — C7 검토 (2026-12-05)

검토자 C7(인지, 구현자 C5·C6과 다른 새 인스턴스). 대상 가지 `p/remove-hill-v4-20261205`,
기준 main `1f80e3e5`, 대상 커밋 `33053e1c..HEAD` 5개. 기존 파일은 고치지 않고 이 파일만 새로
쓴다. 임시 스크립트·산출물은 `experiments/hill_roi/tmp/`(gitignore)에만 두었고 push하지 않았다.

**결론: push 가능 — 막음 0. 고치면 좋음 1(비차단: 비정수 near_scale 잔차), 참고 2(그림 범례 숫자 범위 제거·pHYs 청크).**

---

## 1. 26e4b544 — ROI 가드 두 개 (런타임 코드, 가장 중요)

변경은 `src/line_follower/line_follower/vision.py` +13줄과 `test/test_roi_crop.py` +79줄뿐이다.
비교는 `git show 26e4b544^:src/line_follower/line_follower/vision.py`를 `experiments/hill_roi/tmp/c7/vision_pre26.py`로
꺼내 별도 모듈로 불러 진행했다(합성 영상 + 실차 자율 bag 30프레임).

### (a) 가드 전/후 비트 동일성 — 문제 없음

같은 회색 입력에 대해 `line_mask`, `line_mask_blackhat`, `valid`를 전/후 모듈로 각각 계산해
`np.array_equal`과 차이 칸 수를 셌다. **모든 조합에서 차이 0칸**이었다.

| 설정 | 합성: 선/유효 차이 | 실차 30프레임: raw·undistort 선/유효 차이 |
|---|---|---|
| 기본(보정 없음), `LF_X_FAR=1.3` | 0 / 0 | 0 / 0 |
| 기본, `LF_X_FAR=1.0` | 0 / 0 | 0 / 0 |
| `LF_X_NEAR=0.35`, far 1.0 / 1.3 | 0 / 0 | 0 / 0 |
| `calib_real_1204` (pitch 0.02117), near 0.35 | 0 / 0 | 0 / 0 |
| 12-05 값(fx 499.60165, dist·roll 포함), far 1.0 / 1.3 | 0 / 0 | 0 / 0 |
| 12-05 값 + pitch +3° | — | 0 / 0 |

실차 프레임은 `experiments/hill_roi/in_bags_v4/4_v4_autonomous/fwd_v4_20261204T230704`의
`/camera/image_raw` 앞 30장이다. dist·roll이 있는 12-05 값은 undistort 후에도 0칸이다. 즉
26e4b544의 두 가드는 기본 설정의 출력을 바꾸지 않는다.

### (b) 카메라 뒤 지면 폴백이 기본 설정에서 잘못 걸리지 않는가 — 문제 없음

`vision.py:142-148`은 네 모서리의 `zc=(gx-CAM_X)cosθ-CAM_H sinθ`가 하나라도 `<=0`이면
`0,W,0,H`(전체 프레임)로 폴백한다. 기본 설정에서 `_roi_box` 출력:

| 설정 | `_roi_box` | ROI |
|---|---|---|
| 기본 far 1.3 | `[0, 640, 292, 480]` | 잘림 |
| 기본 far 1.0 | `[0, 640, 301, 480]` | 잘림 |
| near 0.35 far 1.0 | `[0, 640, 301, 480]` | 잘림 |
| `calib_real_1204` | `[0, 640, 308, 480]` | 잘림 |
| 12-05 값 | `[0, 640, 312, 480]` | 잘림 |

IMU 피치가 `pitch_at`의 ±3° 범위(`node_core.py:343-368`)로 흔들릴 때도(장착 피치 ± 3°):
기본 263–320행, `calib_real_1204` 281–339행, 12-05 285–339행으로 **전부 잘림**이고 전체 프레임
폴백은 없었다. 즉 처리 시간 이득이 사라지는 기본 설정은 없다. 참고로 `LF_X_NEAR=0.10~0.157`
구간에서는 폴백이 걸리지만(`[0,640,0,480]`), 그때도 전/후 출력 차이는 0칸이었다.

### (c) 블록 정렬의 범위·비정수 scale — 문제 없음(비정수 잔차는 참고)

`vision.py:172-177`은 `scale != 1`이면 `blk=round(1/scale)`으로 `u0/v0`만 왼쪽으로 당긴다.
`_roi_box`의 `u0/v0 >= 0`이므로 결과도 항상 `>=0`이고, `u1/v1`은 `W/H`로 이미 clip되어 있다.
scale 1.0/0.5/0.75/0.8/0.25/0.6/2.0에서 crop이 모두 영상 안이었다.

전체 경로(`bev_warp`+`blackhat_bev`)와 ROI 경로를 비교하면:

| scale | blk | 선 차이(칸) | 판정 |
|---|---:|---:|---|
| 0.5 | 2 | 0 | 비트 동일(이 커밋이 개선) |
| 0.25 | 4 | 0 | 비트 동일 |
| 0.6 | 2 | 0 | 비트 동일(이 커밋이 개선) |
| 0.75 | 1 | 31(blackhat) / 22(threshold) | 잔차, 전 코드와 동일(회귀 아님) |
| 0.8 | 1 | 31 / 23 | 잔차, 전 코드와 동일(회귀 아님) |

`1/scale`이 정수가 아닌 0.75·0.8은 `blk=1`이라 정렬이 무효이고 전체 경로와 미세하게 다르다.
다만 (i) 26e4b544 이전 코드와 출력이 같아 **회귀가 아니고**, (ii) `near_scale` 기본은 1.0이며
배포 `config/*.yaml`에 0.75/0.8 설정이 없다(`node_core.py:109`만 선언). 그래서 비차단
"고치면 좋음"으로 둔다.

### (d) 새 시험 세 개가 가드를 실제로 검증하는가 — 문제 없음

패키지를 tmp에 복사해 가드를 각각 지운 뒤 `test_roi_crop.py`를 돌렸다.

| 변형 | 결과 |
|---|---|
| 원본 복사본 | 7 passed |
| 폴백 가드(`vision.py:142-148`) 삭제 | `test_roi_behind_camera_falls_back_to_full_frame`만 실패 |
| 블록 정렬(`vision.py:172-177`) 삭제 | `test_scaled_roi_crop_matches_full_warp`만 실패 |

즉 `test_roi_crop.py:109-134`의 세 시험은 가드를 지우면 실제로 깨진다.

---

## 2. 59056256 — 깨진 언덕 도구 정리 — 문제 없음

- `git rm`된 네 파일(`hill_phase_eval.py`, `test_hill_phase_eval.py`, `hillpack_failure_eval.py`,
  `hillpack_planner_ablation.py`)을 가리키는 **비문서 추적 참조는 0**(`*.py`/`*.sh`/`*.yaml`/
  `*.json`/CI grep). 남은 참조는 날짜 박힌 역사 문서와 `experiments/reports/perception.md`의
  옛 명령 블록뿐이고, 그 절마다 `:141,215,339,458,530`에 "도구는 2026-12-05 언덕 삭제로
  제거됨" 안내 줄이 있다.
- `v10_hill_pathmap_eval.py`, `deckfar_cpu_eval.py`, `stage_bench.py` 모두 import OK,
  `--help` exit 0. `v10.CONDITIONS`의 모든 항목을 `LineMap(**c)`로 만들어도 오류 없고
  `map_hill_elev`는 사라졌다(`V9_raw`/`V10_raw`/`V10_path` 모두 False).
- `experiments/reports/perception.md`의 이 커밋 변경은 **추가 10줄(안내 줄 5개 + 빈 줄)뿐**,
  삭제·숫자 수정 0. 역사 기록의 수치는 그대로다.

---

## 3. 52baa091 — 공개 전 경로·작업 지시문 정리 — 문제 없음(참고 2)

- `git diff 1f80e3e5..HEAD`의 **추가 줄**에서 홈/미디어 절대 경로 0, 메일 0, IP 0, 호스트
  이름 0, 알려진 사용자명 0. (기준 main에 이미 있던 경로는 이 가지 추가분이 아니므로 범위 밖.)
- 실행 명령은 인터프리터 절대 경로를 `python`으로 바꾼 것뿐이고, 각 문서·스크립트에 "rosbags·cv2
  가 있는 실험용 환경" 한 줄을 덧붙였다. 숫자·결론 문장은 바뀌지 않았다.
- 추적에서 뺀 `PROMPT` 파일을 가리키는 살아 있는 명령·지시는 0. `experiments/hill_roi/RESULT.md:238`의
  변경 이력 설명 한 곳만 이름을 언급한다.
- `fig_view_series.png`는 80,520 B(≤512 KB). PNG 청크는 `IHDR/pHYs/IDAT/IEND`뿐이고
  `tEXt`/`iTXt`/EXIF는 없다. 범례는 `make_figs.py:59`에서 "before hill deletion (main V4)"로
  들어갔다.
- **참고 1:** 범례 문구가 "before hill deletion (0.36–0.50 m)"에서 "(main V4)"로 바뀌며 숫자
  범위 표기가 빠졌다. 원본 `out/*.npz`의 prehill view 값(0.36/0.45)과 RESULT 본문의 "0.45 m"
  서술은 그대로이므로 결론·데이터 변경은 아니다.
- **참고 2:** RESULT가 "PNG 메타데이터 없음"이라고 적었지만 `pHYs`(픽셀 밀도) 청크는 남아
  있다. 민감 정보가 없는 표준 청크라 문제는 아니다.

---

## 4. 가지 전체 재확인

| 항목 | 결과 |
|---|---|
| pytest (`PYTHONPATH=src/line_follower python -m pytest -q src/line_follower/test`) | **217 passed, 6 skipped** (21.61 s, 1회) |
| 추적 YAML 파싱·삭제 키 | **89개 파싱 성공, 잔존/파싱 문제 0** (`experiments/hill_roi/tmp/scan_yaml.py`) |
| G1 지도 해시 5개(저장 `out/*.npz` 재계산) | 5/5 RESULT와 일치 |
| G1 지도 해시 1개(현재 코드 새 재생) | `teleop_192753` 297프레임, `view_min 1.0`, `map_sha ab554aedfd93b7b9` = RESULT |
| G4 마스크 해시(`official_roi.py` 현재 코드) | AB `cae0e73ca581dec6`(503, 조각 2.107), BA `4d00da8c49023082`(457, 1.672) — 2/2 일치 |

G4는 1회 실행이라 절대 시간(AB 1.18 ms, BA 1.15 ms)은 **미확인**이다(해시는 결정적이라 일치).
G3 처리 시간 재측정, 폐루프 완주율, Jetson 실측은 **재현 안 함**.

---

## 5. 오너 승인 범위 확인 — 문제 없음

`git diff 1f80e3e5..HEAD -- src/line_follower/config src/line_follower/launch`는
`robot.yaml`·`rule.yaml`의 언덕 키 삭제와 `rule_hill.yaml`·`rule_plane.yaml` 파일 삭제뿐이다.
추가 줄 3개는 모두 주석이고, 삭제된 키는 `test_fixed_view.REMOVED_HILL_KEYS`의 언덕 키와
일치한다. `competition.yaml`과 `launch/`는 **변경 0**. 승인 범위(언덕 시야 축소 코드 삭제 +
ROI 잘라내기) 밖의 기본값 변경은 없다. 26e4b544의 가드도 1장에서 확인한 대로 기본 설정
출력을 바꾸지 않는다.

---

## 6. 최종 판정

**push 가능 (막음 0).** 요청된 5개 항목은 모두 통과했다. 비차단 메모는 두 가지다.

| 심각도 | 위치 | 내용 |
|---|---|---|
| 고치면 좋음(비차단) | `src/line_follower/line_follower/vision.py:175` | `1/scale`이 정수가 아닌 0.75·0.8은 정렬이 무효라 전체 경로와 22–31칸 다르다. 회귀는 아니고 배포 설정에 없음 |
| 참고 | `experiments/hill_roi/make_figs.py:59`, `RESULT.md:241` | 그림 범례 숫자 범위 제거, `pHYs` 청크 잔존(민감 정보 아님) |

커밋 시에는 이 파일만 `git add`해야 한다. 작업 폴더에 추적되지 않은 `experiments/hill_roi/PROMPT.txt`가
남아 있으므로 `git add -A`를 쓰지 않는다.

C7_DONE — push 가능 (막음 0; 고치면 좋음 1은 비차단)
