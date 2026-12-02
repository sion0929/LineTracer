# 판단(planning) 실험 도구

판단 노드(`src/line_follower/line_follower/planning/`)를 주행 없이, 또는 Gazebo에서 짝지어 시험하는 도구다.

## 1. 오프라인 채점 `offline_eval.py`

인지 로그(`experiments/planning_logs/`)를 프레임마다 `LineMap`에 다시 쌓고, 그 시점마다 판단(`replan()`)을 돌려 정답 중심선과 비교한다. ROS·시뮬레이터가 필요 없다. 맵 100개에 약 80초 걸린다(15 프로세스).

```bash
bash experiments/worlds/make_decoy1000.sh 0            # 정답 맵 (처음 한 번)
python3 experiments/planning/offline_eval.py experiments/planning_logs/V3-NearRule640Hill \
    --planner judge --jobs 15 --out experiments/planning/results/judge_V3.json
# 파라미터 바꿔 보기: --set finish_min_dist=0 judge.t_near=0.8
```

| 지표 | 뜻 |
|---|---|
| wrong | 경로 앞 0.6 m 안에 정답에서 5 cm 넘게 벗어난 점이 있는 프레임 비율 (가짜 길·오검출을 탐) |
| lost | 경로가 5 cm 미만인 프레임 비율 |
| derail | 경로 시작이 로봇에서 15 cm 넘게 떨어진 횟수 (그때 경로 기억을 지우고 다시 시작) |
| errN | 경로 앞 0.30 m의 최대 횡오차 평균 [cm] (제어가 따라가는 부분) |
| finish | 결승 T: `ok` 맞음, `early/bad` 너무 이르거나 엉뚱한 곳(가짜 T), `-` 놓침 |
| ms95 | `replan()` 처리 시간 p95 (이 PC) |
| wrong_s | 틀린 프레임의 정답 경로상 위치 [m] (결과 JSON) — 그 지점을 `t_debug.py --s`로 본다 |

**한계:** 로그는 로봇이 정답 경로를 0.2 m/s로 재생한 것이라 개루프다. 판단이 틀려도 로봇은 정답을 따라가므로, 제자리 회전·코너 맴돌기처럼 폐루프에서만 생기는 문제는 여기서 안 보인다(→ 3장 Gazebo). 로그의 인지는 V0/V3(시야 0.85 m)이고 지금 기본값은 V9(1.3 m)다.

## 2. 그림으로 보기 `t_debug.py`

```bash
python3 experiments/planning/t_debug.py experiments/planning_logs/V3-NearRule640Hill/0062_decoy_0061 \
    --planner judge --s 11.6 --out w.png          # 정답 경로 11.6 m 지점
python3 experiments/planning/t_debug.py RUN --planner rule --set finish_min_dist=0 --out t.png   # 결승 T 판정 순간
```
회색 = 본 적 있음, 흰색 = 선, 초록 = 정답, 빨강 = 판단 경로, 파랑 = 로봇, 노랑 원 = 결승 T. 위쪽이 +y.

## 3. Gazebo 짝 비교 (폐루프)

랩 컨테이너(`TEAM_GUIDE.md` 4장)에서 같은 맵을 두 판단으로 돌린다. **`--follower experiments/user_base/run_user.py`를 꼭 준다**(안 주면 패키지가 아닌 옛 `experiments/follower.py`가 돈다).

```bash
export LAB_NAME=lf_a LF_PARAMS=/ws/src/line_follower/config/rule.yaml      # 컨테이너 안, V9 기본값
python3 experiments/bench.py experiments/worlds/suites/decoy1000/part0/maps/decoy_00{00..19}.sdf \
    --follower experiments/user_base/run_user.py \
    --profile 'rule=-p planner:=rule' --profile 'judge=-p planner:=judge' --jobs 6 --off 0.12 --output out/plan_g20
```
튜닝은 decoy1000 학습 맵(0000–0899)으로만 한다. 공식 트랙과 시험 맵(0950–0999)은 마지막 확인용이다(R8).

실패한 주행만 모아 그 순간의 지도와 경로를 한 장에 그리기(주행은 `--follower experiments/planning/run_judge.py`로 돌려 인지 로그를 남긴다):
```bash
python3 experiments/planning/fail_sheet.py out/plan_g20c --profile rule --out sheet.png
python3 experiments/planning/t_debug.py out/plan_g20c/19_03 --planner judge --params src/line_follower/config/rule.yaml --s 1.1 --out t.png
```
Gazebo 주행 로그는 오도메트리가 미끄러져 정답(초록)이 지도와 몇 cm–십여 cm 어긋나 보일 수 있다. 판단 경로(빨강)는 지도(흰색)와 비교해서 본다.

짝 비교 통계: `python3 experiments/planning/pair_stats.py out/plan_g20d --a rule --b judge`

**주의:** bench는 주행마다 소스를 새로 읽는다. 배치가 도는 동안 판단 코드를 고치면 앞뒤 주행의 판단이 섞인다.

기능을 하나씩 끈 짝 비교: `planner:=judge:noblind`, `judge:nomem`, `judge:nocross`, `judge:nocorner`, `judge:nofinish`(더미의 거리 기준 결승). 실험 기능 켜기: `judge:coast`(기각, 기본 꺼짐).

## 4. 결과 기록

| 날짜 | 판단 | 오프라인 V3 (wrong / derail / 결승 맞음 / 가짜 T) | 오프라인 V0 | 메모 |
|---|---|---|---|---|
| 2026-11-30 | rule (기본 `finish_min_dist` 10 m) | 0.31 % / 6 / 96 / 1 | 0.29 % / 1 / 98 / 0 | 더미 |
| 2026-11-30 | rule (실제 설정 14 m) | 0.60 % / 7 / 27 / 0 | – | `config/*.yaml` 값. 14 m보다 짧은 트랙은 결승을 못 잡음 |
| 2026-11-30 | judge (1차) | 0.37 % / 5 / 96 / 0 | 0.25 % / 1 / 98 / 0 | 결승 T 모양 판정, 막다른 곁가지 → 안 본 구멍 너머 직진, 지도와 어긋난 기억 경로 버리기 |
| 2026-11-30 | judge (+교차로 직진) | 0.35 % / 6 / 96 / 0 | 0.16 % / 1 / 98 / 0 | 교차로에서 옆 가지로 굳은 경로를 직선 팔이 보이면 직진으로 다시 그림. V3 wrong의 대부분은 0062 하나(인지가 진짜 선을 지움) |
| 2026-11-30 | judge (+미끄러짐 대응) | 0.35 % / 6 / 96 / 0 | **0.15 %** / 1 / 98 / 0 | 결승 T: 팔 끝 너머 옆에 선이 이어지면 거부(두 번 그려진 코너). 교차로: 직진 팔이 12 cm 틈 뒤·옆 4 cm 어긋나도 인정. (4–40 cm 중 40 %로 넓혔을 때는 V0 0.45 %로 나빠져 되돌림) |

| 2026-11-30 | judge (+ㄱ자 코너 연결) | 0.24 % / 4 / 96 / 0 | 0.08 % / 1 / 98 / 0 | 다시 잡은 선이 진행 방향과 50° 넘게 어긋나면(꼭짓점이 사각지대) 대각선 대신 진행 방향 → 꼭짓점 → 선 방향으로 잇기(반경 5 cm) |
| 2026-11-30 | judge (교차로 규칙 보완: 곧은 접근·꺾인 쪽 직각 선·덩어리 거르기) | 0.26 % / 4 / 96 / 0 | 0.08 % / 1 / 98 / 0 | 공식 트랙 코너 원 오작동 수정 |

**Gazebo 폐루프 짝 비교** (V9 `rule.yaml`, decoy 학습 맵, 동시 5개, `pair_stats.py`)

| 판단 버전 | 맵 | 더미 | judge | 더미만 / judge만 성공 | McNemar p |
|---|---|---|---|---|---|
| judge (+교차로 직진 1차) | 0000–0019 × 2 (`plan_g20d`) | 7/40 | 12/40 | 2 / 7 | 0.18 |
| judge (+미끄러짐 대응) | 0000–0019 × 4 (`plan_g20f`, `plan_g20g`, 같은 소스) | 16/80 | **30/80** | 4 / 18 | **0.004** |
| judge (+ㄱ자 코너 연결) | **새 맵** 0020–0039 × 2 (`plan_g20h`) | 6/40 | 10/40 | 1 / 5 | 0.22 |
| judge (교차로 규칙 보완, 아래) | 0000–0019 × 4 (`plan_g20i`, `plan_g20j`) | 20/80 | **32/80** | 4 / 16 | **0.012** |
| 같은 버전 | **공식 트랙** × 20 (`plan_official3`, `plan_official4`) | 15/20 | 14/20 | 3 / 2 | 1.0 |
| 같은 버전 | `official_like50` 처음 20개 × 1 (`plan_ol20`, 코너 원·연결 교차로 포함) | 3/20 | 5/20 | 1 / 3 | 0.63 |
| 같은 판단 (속도 개선 전후) | 공식 트랙 × 20, **동시 2개**(`plan_official_j2`, `plan_official_j2b`) | 18/20 | 16/20 | 4 / 2 | 0.69 |
| 합계 | 공식 트랙 × 40 (위 네 배치) | 33/40 | 30/40 | 7 / 4 | 0.55 |
| judge (+결승: 경로 1.0 m 이하·줄기 20° 이하) | 공식 트랙 × 20, 동시 2개 (`plan_official_j2c`(+`_fill`), `plan_official_j2d`) | 15/20 | 16/20 | 4 / 5 | 1.0 |
| judge (+교차로 규칙이 로봇 방향을 쓰지 않음) | 공식 트랙 × 20, 동시 2개 (`plan_official_j2e`) | 14/20 | 14/20 | 4 / 4 | 1.0 |

| judge (+교차로·기억 경로 미끄러짐 대응) | 공식 트랙 × 20, 동시 2개 (`plan_official_j2f`) | 18/20 | 18/20 | 2 / 2 | 1.0 |

(j2f의 judge 실패 2건: 6.87 m는 더미와 같은 경로, 11.89 m 멈춤은 코너 원 호를 결승 T로 본 것 → 결승 판정 보완: 줄기가 지도 선 위, 두 팔 길이 차 7.5 cm 이하. 공식 로그 279개 재생에서 이른 결승 0건.)

| judge (+결승: 줄기가 지도 선 위·두 팔 길이 차 7.5 cm 이하) | 공식 트랙 × 20, 동시 2개 (`plan_official_j2g`) | 18/20 | 17/20 | 3 / 2 | 1.0 |

(j2g: judge 실패 3건(2.99·3.88·8.85 m) 모두 실패 지점까지 더미와 같은 경로(`path_diff.py`) → 판단 무관. judge가 결승 T를 받아들인 17회는 모두 14.80–15.11 m(트랙 끝), 가짜 결승 0. 2 cm 이하 구간 더미 13.00, judge 13.18.)

| **최신 judge (둥글리기 기본)** | 공식 트랙 × 60, 동시 2개 (`plan_official_j2h`, `_j2i`, `_j2j`), 더미 대 judge | 46/60 | **55/60** | 3 / 12 | **0.035** |
| 같은 버전, **4노드 분리 모드** (`run_split.py`, 실제 대회 구성) | 공식 트랙 × 10, 동시 2개 (`plan_split_official`) | 8/10 | **10/10** | 0 / 2 | 0.50 |
| 같은 버전, **시험 분할** (한 번도 안 쓴 맵, R8) | decoy 0950–0999 × 1 (`plan_test50`) | 11/50 | 14/50 | 3 / 6 | 0.51 |

(4노드 10회: 2 cm 이하 구간 더미 13.12, judge 13.30; 랩 64.0 대 62.3 s. 공식 60회: 2 cm 이하 구간 더미 13.07, judge 13.02; 랩 64.4 대 62.4 s. 시험 분할은 공식 트랙·튜닝에 쓰지 않은 맵이라 편향 없는 확인이다: 같은 방향(+3)이지만 차이는 작고 유의하지 않다.)
| **채택: 급코너 둥글리기** (`judge:round` → 기본값, 끄기 `judge:noround`) | 공식 트랙 × 30, 동시 2개 (`plan_official_round`, `plan_official_round2`) | judge 25/30 | round **28/30** | 2 / 5 | 0.45 |
| 같은 비교 | decoy 0000–0019 × 2 (`plan_g20_round`) | judge 13/40 | round **20/40** | 2 / 9 | 0.065 |
| 합계 (70쌍) | | | | 4 / 14 | **0.03** |

(둥글리기: 경로 앞 0.6 m 안의 45–135° 꺾임을 꼭짓점 앞뒤 6 cm 접선의 2차 곡선으로 바꿈. 랩 63.6 → 62.4 s, 공식 2 cm 이하 구간 13.16 → 12.96(약간 손해). 오프라인 개루프 채점은 정답 코너와 어긋나 V3 0.29 → 0.39 %, derail 4 → 9로 나빠 보이지만 폐루프 완주는 좋아짐. 공식 로그 120개 재생: 이른 결승 0.)
| 둥글리기 크기 (`judge:round_t=…`, 튜닝 맵) | decoy 0000–0039 × 2 (`plan_g20_roundt`, `plan_g20b_roundt`) | 6 cm 27/80 | 8 cm 30/80 (11 / 14, p = 0.69); 4 cm 12/40 대 6 cm 17/40; 10 cm 11/40 대 6 cm 10/40 | | 차이 없음 → 6 cm 유지 |
| 확인: 공식 트랙 전용 `speed_profile`(거리 기준 0.7 m/s 구간)이 decoy 실패 원인인가 | decoy 0000–0019 × 2 (`plan_g20_noprof`), judge 대 judge+`speed_profile:=[0.0]` | judge 17/40 | 끔 14/40 (5 / 2, p = 0.45) | | 원인 아님 (10 m 이후 실패가 많은 것은 맵 쪽 사정) |
| 기각: `judge:bridge` (짧게 끊긴 경로 → 부채꼴 안 지도 선에 곡선 연결) | 오프라인 V3 / V0 로그 | 0.39 / 0.09 % | 0.51 / 0.22 %, 결승 96/98 → 95/97 | | 트랙의 다른 부분에 이어 붙음 → 기본 꺼짐 |
| 기각: `trace_wide:=true` (예각 100–150° 코너 따라가기) | 공식 트랙 × 10, 동시 2개 (`plan_official_wide`), judge 대 judge+wide | judge 9/10 | wide **0/10** | 9 / 0 | 0.004 |
| 최신 judge | `irregular` 10개 + `corner_repeat` 2개 × 2 (`plan_irr`, 튜닝 맵) | 3/24 | 4/24 | 0 / 1 | 1.0 |

(irregular는 둘 다 0/20: 대부분 같은 맵의 같은 거리(1.02, 1.3, 2.5, 4.5 m)에서 함께 이탈 — 급회전 연속 구간의 추종(제어) 한계. corner4_flat/hill은 더미 3/4, judge 4/4.)

`path_diff.py`로 judge 실패 6개를 더미와 비교: 6.22 m는 더미와 같은 경로(판단 무관), 3.5·11.4 m는 실패 전에 갈라지지 않음, 12.5–12.8 m 두 개와 13.8 m 하나는 실패 0.5–0.6 m 전부터 더미와 갈라짐(다음 분석 대상).
| 기각: `judge:coast` (경로가 15 cm 미만이고 안 본 곳으로 끝나면 15 cm 직진 연장) | 공식 트랙 × 10, 동시 2개 (`plan_official_coast`), judge 대 coast | judge 8/10 | coast 6/10 | 2 / 0 | 0.50 |

공식 트랙의 남은 실패: 2.9–3.5 m 코너(더미도 1회)와 11–12.7 m 코너 원·교차. 실패 직전 프레임은 더미와 judge가 같은 경로를 낸다(제어·자세 몫, `NOTES_FOR_TEAMS.md`). judge 판단 시간 p95는 코너에서 2.8 ms(더미 2.4 ms, 이 PC).

**공식 트랙에서 배운 것 (2026-11-30):** decoy 타일 맵만으로 다듬은 교차로 직진 규칙이 공식 트랙의 코너 원(반경 8–12 cm, 접선으로 갈라져 270° 돌고 지나온 길을 가로지름)에서 오작동해 judge가 0/10이었다(더미 10/10). 고친 뒤 14/20(더미 15/20, 같은 배치). 교차로 직진은 이제 (1) 꺾이기 전 8 cm가 곧고, (2) 꺾여 들어간 쪽의 선이 4–16 cm 곧게 직각으로 뻗고, (3) 직진 팔이 덩어리가 아닌 선일 때만 쓴다(180° 가까이 되돌아가는 경로는 예외). decoy 맵에는 코너 원·연결 교차로가 없으니, 교차로 관련 변경은 `official_like50` 같은 세트로도 확인해야 한다.
완주한 공식 트랙 주행의 2 cm 이하 구간 수: 더미 13.13, judge 13.21 (/14).

공통 실패(더미·judge 같은 자리)의 원인과 다른 팀 전달 사항: [`NOTES_FOR_TEAMS.md`](NOTES_FOR_TEAMS.md).
CI(2026-12-01, 랩 컨테이너, 커밋 `d03af45`, 둥글리기 포함): SHA256, 정적 정책 6개, 패키지 경계, 전체 빌드 + colcon test 308개 통과, 대회용 Release 빌드 통과. rosdep 키 해석은 안 돌림(네트워크).

decoy 튜닝 맵 judge 실패 46건(`plan_g20i`, `plan_g20j`)을 최신 judge로 `path_diff.py` 재생: 약 40건은 실패 지점까지 더미와 같은 경로, 나머지도 갈라진 시점에 이미 지도가 크게 뒤틀린(길을 잃은) 뒤였다. 남은 실패는 판단 몫이 아니다(`NOTES_FOR_TEAMS.md`).

Gazebo 폐루프(decoy 0000–0019, V9, 동시 5–7개)는 같은 설정·같은 맵도 주행마다 결과가 크게 갈린다(더미 0018: 성공·실패·성공). 비교는 맵당 2회 이상 짝지어 McNemar로 본다.

**처리 시간 (2026-12-01, 이 PC, 공식 트랙 로그 40개 `plan_official_j2g` 재생, 동시 4개):** 더미 p95 중앙값 3.34 ms(최대 3.71), judge 3.84 ms(최대 4.01). Jetson은 안 돌림. 인지 문서의 더미 Jetson p95 약 6 ms와 이 PC 3.3 ms의 비(약 1.8배)로 어림하면 judge는 Jetson에서 약 7 ms로, 목표 15 ms 안이다(추정, 실측 아님).

## 5. 제어용 local path 토픽 `/lf/local_path` (2026-12-01)

`/lf/path`(LinePath)는 그대로 두고, judge가 같은 경로를 **점마다 출처·신뢰도와 속도 제한을 붙여** `/lf/local_path`(`line_follower_interfaces/LocalPath`, 로봇 기준 `base_link`)로 함께 낸다(`planning/local_path.py`, `JudgePlanner.publish_local_path`). 정보 없는 길·끊긴 길에서 제어가 얼마나 믿고 달릴지 정할 수 있게 하려는 것이다. 장애물 회피는 이 PR에 넣지 않았다.

| 필드 | 값 |
|---|---|
| `points[].source`, `confidence` | `SOURCE_OBSERVED` 1.0: 카메라가 본 선 위(지도 선 1.5 cm 안) / `SOURCE_MEMORY_UPDATED` 0.6: 선이 안 그려진 곳을 기억·연결한 구간 / 0.4 → 0.1: 경로 끝이 'open'이면 마지막 곡률을 유지해 0.25 m 더 예측한 점 |
| `uncertainty` | 1 − confidence |
| `target_point`, `target_heading` | 경로를 따라 0.25 m 앞 점과 그 방향 |
| `speed_limit` | min(v_max, 'open' 끝까지 제동 거리, 앞 0.8 m 최대 곡률의 sqrt(a_lat / κ)) — 곡률은 경로를 3 cm 간격으로 다시 뽑아 계산(틈을 이은 곳의 점 간격 튐을 꺾임으로 읽지 않게) |
| `mode` | 앞 15점 중 60 % 이상이 본 선이면 VISION_TRACKING, 아니면 MEMORY_TRACKING |

**시각화:** `python3 experiments/planning/local_path_video.py out/lp_smoke/01_01 --out out/local_path_official.mp4` — bench 주행의 인지 로그를 judge로 다시 돌려(오프라인, 같은 코드) 점의 출처·신뢰도, 목표점, `speed_limit`, `mode`를 그린다. 공식 트랙 한 바퀴(판단 1813회): VISION 1704, MEMORY 109(사각지대 코너에서 끝이 'open'이 되며 예측 점이 붙음), `speed_limit` 평균 0.19 m/s, 최저 0.06 m/s(직각 코너).

**확인 (2026-12-01, 이 브랜치 코드):** 로컬 CI 단계(정적 검사, 패키지 경계, 전체 빌드 + colcon test 314개 실패 0, 대회 패키지 Release 빌드) 통과. 랩 컨테이너 ROS에서 `/lf/local_path` 송수신 확인(점 41개, 본 선 1.0, 목표점 0.27 m, 0.25 m/s, VISION, `base_link`). 공식 트랙 짝 10회(`out/lp_official`, bench, V9 `rule.yaml`): 더미 7/10(랩 64.6 s), judge **10/10**(랩 62.7 s), McNemar p = 0.25. 구간 정확도 점수(도달+2 cm, 48점 중) 더미 40.9, judge 45.6. local path는 경로·명령을 바꾸지 않으므로(토픽만 추가) 주행 차이는 기존 judge 판단에서 온다.

**다른 맵 (2026-12-02, 이 브랜치 코드, `out/lp_maps`, 튜닝 맵, 맵당 1회 짝):** official_like50 20개(끊긴 선·언덕·곁가지) + decoy 0000–0009. 완주 더미 2/30, judge 5/30(judge만 4, 더미만 1, p = 0.38). official_like50 7개 맵은 두 판단 모두 0.4–0.6 m에서 같은 자리 이탈(판단 무관, 출발 직후). 시각화(judge 완주 판): `normal_5005`(끊긴 선 1·언덕 2, MEMORY 152/1915), `hard_5000`(끊긴 선 3, MEMORY 180/1685), `decoy_0004`(가짜 길, MEMORY 87/1250). 끊긴 곳에서 경로 끝이 'open'이 되면 예측 점 12개가 붙고 MEMORY 모드·속도 제한 0.06–0.15 m/s로 내려간다.

**보정 (2026-12-02):** 위 30개 중 좌우 반전 맵(`_m`) 9개는 맵 생성기 버그로 언덕 구간의 선이 경사로 바닥 아래에 묻혀 있다(`experiments/worlds/gen_world.py` 반전 처리, `NOTES_FOR_TEAMS.md` 8장). 카메라가 선을 볼 수 없어 두 판단 모두 0/9이므로 비교에서 뺀다. **유효 21개 맵(official_like 11 + decoy 10): 완주 더미 2/21, judge 5/21**(judge만 4, 더미만 1, p = 0.38). 출발 직후(0.4–0.6 m) 이탈 7개는 모두 첫 언덕이 출발 바로 앞에 있는 반전 맵이다.

## 6. 못 본 구간 너머 선 잇기 `LINK_UNSEEN` (2026-12-02, 기본 켬, `judge:nolink`로 끔)

경로가 카메라가 한 번도 보지 않은 땅(지도 `seen` = 0: 사각지대, 언덕 너머, 시야 밖)에서 'open'으로 끝나고, 그 너머에 같은 방향으로 이어지는 선이 지도에 있으면 접선 곡선으로 잇는다. 가는 길은 전부 안 본 땅이어야 하고(본 빈 땅은 3 cm까지만: 진짜 끊김·끝은 '본 빈 땅'), 찾은 선은 35° 안에서 같은 방향으로 15 cm 이상 이어져야 한다. local path에서 잇는 구간은 기억(0.6)으로 나간다.

| 오프라인 (인지 로그 100개씩, `offline_eval.py`) | nolink | link |
|---|---|---|
| V3 틀린 경로 / 끊긴 경로 / 이탈 | 0.39 % / 1.26 % / 9 | **0.35 % / 1.01 % / 8** |
| V0 틀린 경로 / 끊긴 경로 / 이탈 | 0.086 % / 1.29 % / 3 | 0.112 % / **1.03 %** / 4 |
| 결승 T | 96 / 98 | 96 / 98 |
| 판단 시간 p95 최대 (벡터화 후) | — | 7–10 ms |

Gazebo 짝 비교(`out/link_bench`, 맵당 1회): official_like 비반전 11개 4 대 4, decoy 0000–0009 2 대 2, 공식 트랙 5 대 5 → 합계 11/26 대 11/26(link만 2, nolink만 2, p = 1.0). link 쪽이 일찍 이탈한 decoy 3개·official_like 2개는 재생해 보면 link가 한 번도 일어나지 않은 주행이라 Gazebo 주행마다 생기는 차이다. 폐루프 완주 차이는 이 횟수로는 보이지 않는다.

## 7. 팀 공통 맵 common10 (2026-12-02, Gazebo, 맵당 3회 짝, `out/common8`)

`hillv_0016`·`hillv_0018`은 저장소에 없어 8개만 돌렸다(tile_*은 `gen_tiles.py --n 60` 재생성, 길이 일치). judge = 이 브랜치(못 본 곳만 보간 + 못 본 구간 잇기).

| 맵 | judge | rule | 비고 |
|---|---|---|---|
| 0_official | 3/3 | 2/3 | |
| corner4_hill | 3/3 | 3/3 | |
| tile_017 (판단) | 0/3 (10.9, 6.9, 11.2 m) | 0/3 (4.0, 6.0, 6.7 m) | judge가 더 멀리 감 |
| tile_057 (판단) | 0/3 (4.2–5.4 m) | 1/3 | |
| tile_050 · tile_046 · tile_054 · decoy_0026 | 0/12 | 0/12 | 두 판단이 매번 같은 자리 이탈 |
| 합계 | 6/24 (랩 61.2 s) | 6/24 (랩 60.6 s) | |

tile_057·tile_017 이탈 순간을 재생하면 언덕을 지난 뒤 지도가 정답 선에서 약 20 cm 어긋나 있고 경로는 지도 선을 따른다(인지·오도메트리). 카메라 영상: `local_path_video.py out/common8/01_01 --camera` (공식), `08_01` (corner4_hill), `04_01` (tile_017).

**보간 범위 수정 (2026-12-02):** local path 예측이 '본 빈 땅'에서 멈추면 경로 끝이 짧아져 지도가 아직 정리되지 않은 곳에서 판단이 늦어졌다(영상 확인). 기본값을 다시 **본 곳도 보간**으로 바꾸고, 멈추는 방식은 `judge:seencut` 옵션으로 남겼다. 못 본 구간 잇기가 본 땅을 지나도 되는 길이(`judge.link_seen_max`)를 넓히면 오프라인에서 틀린 경로만 늘어 3 cm를 유지한다:

| link_seen_max | V3 틀린 / 끊김 / 이탈 | V0 틀린 / 끊김 / 이탈 |
|---|---|---|
| **0.03 m (기본)** | **0.35 %** / 1.01 % / 8 | **0.11 %** / 1.03 % / 4 |
| 0.15 m | 0.56 % / 1.01 % / 8 | 0.24 % / 1.03 % / 5 |
| 0.30 m | 0.66 % / 1.01 % / 9 | 0.40 % / 1.02 % / 5 |
