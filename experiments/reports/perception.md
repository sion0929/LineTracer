# 인지 작업 기록 · 2026-12-01

기준 커밋 `ba69707`, 작업 브랜치 `lead-perception`. 원본 맵과 LEAD의 결과는 읽기 전용으로 확인했다. Gazebo는 이 worktree를 마운트한 `lf_perc`에서만 실행했다.

## Gazebo 언덕 전 이탈

생성기의 램프 배치 조건은 좌우 한 타일씩 비웠다. 램프 반폭은 33 cm이고, 두 타일 거리(44 cm)에서 주행하는 Waffle Pi의 바퀴는 중심에서 15.3 cm까지 돌출한다. 따라서 정렬된 바퀴도 램프 측면을 4.3 cm 침범할 수 있다. `hillv_0001`, `hillv_0003`의 기존 이탈 위치가 이 구간과 겹쳤다. `hillv_0001` 원본 재현에서는 차량이 평지 기준선에서 벗어나기 전부터 오도메트리와 GT 자세가 크게 벌어졌다.

인접 경로가 있는 경우에만 램프 폭을 66 → 44 cm로 줄이는 보정을 시험했다. 현재 생성기에서는 `--narrow-adjacent-ramps`로 선택한다. 보정한 형상은 옆 경로의 바퀴에 6.7 cm의 정적 여유를 주며, 높이와 중심선, 시작 자세와 조명을 보존한다. 생성기의 SDF 충돌체와 시각 형상, 맵 JSON의 `width`가 일치한다. 동일 시드로 만든 `tiles60` 60개의 중심선과 STL이 이전 생성본과 일치했고, 전체 51개 램프 중 41개 폭이 줄었다. 별도 3–11 cm 높이 생성 스모크 60맵에서는 40개 폭이 줄었다.

| 맵 | 기존 LEAD V9 최대 도달 | 기존 LEAD hillview 최대 도달 | 수정 폭 V9 최대 도달 |
|---|---:|---:|---:|
| hillv_0001 | 1.22 m | 1.24 m | 9.22 m |
| hillv_0003 | 1.90 m | 1.93 m | 3.79 m |

현재 컨테이너에서 원본 `hillv_0001`도 1.08 m에 조기 이탈했다. 폭 수정 뒤 두 맵은 기존 이탈 지점을 넘겼고 후속 구간에서 이탈했다. `hillv_0004`의 4.02 m 정체는 인접 차선이 아닌 10.2 cm 램프의 진입부에 해당한다. 두 기존 설정에서 정체 중에도 전진 명령이 있었고 월드 좌표가 움직이지 않았다. 이 정체의 원인은 추가 확인이 필요하다.

시각 형상·조명·STL을 원본으로 유지하고 충돌체 폭만 44 cm로 바꾼 별도 주행에서 `hillv_0001`은 11.50 m, `hillv_0003`은 5.63 m까지 도달했다. 두 맵의 조기 이탈 구간에서는 물리 간섭의 영향을 확인했다.

원본 `tiles60` 40–49는 SDF 10개 모두 기동했고 V9로 2/10 완주했다. `tile_041` 81.72 s, `tile_043` 77.62 s이며 나머지는 2.80–12.51 m에서 미완주했다. Gazebo의 수정 폭 검증은 동일 SDF 사본에서 램프 충돌체와 시각 형상의 폭만 바꾸고 STL, 중심선과 높이를 고정했다.

`hills_var60` 40–49의 V9 짝 비교에서는 원본 1/10, 수정 폭 0/10 완주였다(Fisher 양측 p=1.00). 평균 최대 도달은 7.88 → 6.57 m였다. 실제 폭이 바뀐 5맵에서는 양쪽 모두 0/5 완주였다. `hillv_0047`의 최대 도달은 1.72 → 5.63 m, `hillv_0049`는 10.43 → 3.30 m였다. 기준선에서 유일하게 완주한 `hillv_0044`는 양쪽 램프 폭이 66 cm로 같았다. 이 비교는 측면 간섭을 해소한 결과와 전체 완주율 향상의 근거를 구분해야 한다.

## 평대 원거리 평가

`deck_far_eval.py`는 로그 자체의 BEV 해상도와 범위를 사용해 V9 원시 지도 갱신을 재생한다. 로그의 평대 상태와 JSON 평대에 동시에 해당할 때, 그 프레임에서 새로 활성화된 5 mm 지도 칸만 센다. GT는 경로, 갈래, T자 표시를 포함한 모든 잉크의 5 mm 표본이다. 2 cm 허용오차로 전방 6개 거리 구간의 정밀도와 재현율을 계산한다. 재현율 분모는 좌우 ±1.2 m 공통 창의 GT와 유효 시야에 들어온 GT 두 가지다. 같은 위치를 나중에 다시 관측한 효과와 최종 누적 지도 성능은 이 지표에 포함되지 않는다. 과거 로그는 add-only 마스크와 노드 사이의 프레임 유실을 기록하지 않는다.

`track/b-dlseg`의 `experiments/reports/codex-2.md`, G2 고정 집계 및 `shadow-hills.csv`를 확인했다. 기존 DL 후보는 다섯 맵의 원거리 경로 가용률과 오차가 서로 엇갈렸고, 1.15 m 후보 테스트의 hills60 완주는 모두 0/12였다. 보고서에서 사용한 10 cm 공통 진행 위치 비교를 평대 평가에 옮겼다. 같은 맵·반복·10 cm 평대 구간에서 위치 5 cm와 방향 10° 이내인 프레임을 1:1로 짝짓는다.

완료된 로그에서 `tiles60` 58쌍(프레임 1,321쌍), `hills_var60` 30쌍(프레임 893쌍)을 비교했다. `tiles60`의 `A2_tile_041`과 `A2_tile_054`는 기준 로그가 없어 제외했다. 같은 맵과 시드, 조명·질감 설정, 프레임률을 확인했다. 후보 시작 로그의 `hill_far_equiv`는 1.5였고 오르막·내리막 확장 설정은 각각 0.0이었다. 두 설정은 뷰 전환 방식도 달라 근거리 차이를 높이 기반 확장만의 효과로 해석할 수 없다.

### tiles60

| 전방 거리 | 새로 활성화된 칸, 기준 → 후보 | 정밀도, 기준 → 후보 | 공통 창 재현율, 기준 → 후보 |
|---|---:|---:|---:|
| 0.3–0.7 m | 20,679 → 24,292 | 98.68% → 96.62% | 6.95% → 6.98% |
| 0.7–1.0 m | 30,035 → 31,684 | 97.37% → 95.09% | 14.94% → 14.84% |
| 1.0–1.3 m | 27,265 → 27,227 | 93.01% → 92.58% | 12.17% → 11.50% |
| 1.3–1.6 m | 0 → 4,310 | — → 74.43% | 0.00% → 3.65% |
| 1.6–1.9 m | 0 → 0 | — → — | — → — |
| 1.9–2.2 m | 0 → 0 | — → — | — → — |

### hills_var60

| 전방 거리 | 새로 활성화된 칸, 기준 → 후보 | 정밀도, 기준 → 후보 | 공통 창 재현율, 기준 → 후보 |
|---|---:|---:|---:|
| 0.3–0.7 m | 11,733 → 10,983 | 99.26% → 98.55% | 6.50% → 6.59% |
| 0.7–1.0 m | 15,324 → 13,993 | 97.87% → 97.39% | 12.61% → 12.16% |
| 1.0–1.3 m | 19,290 → 16,367 | 95.05% → 94.57% | 13.58% → 11.36% |
| 1.3–1.6 m | 0 → 3,218 | — → 68.71% | 0.00% → 3.61% |
| 1.6–1.9 m | 0 → 23 | — → 0.00% | 0.00% → 0.00% |
| 1.9–2.2 m | 0 → 0 | — → — | — → — |

1.3–1.6 m의 후보 유효 시야 기준 재현율은 `tiles60` 4.58%, `hills_var60` 4.59%였다. 1.6–1.9 m의 가변 언덕 후보는 23칸을 기록했으며 모두 2 cm 허용오차 밖이었다. 같은 거리대의 `tiles60`은 짝 비교에 들어간 GT가 없었다.

## 실행 명령

```bash
sg docker -c 'LAB_NAME=lf_perc tools/lab_env.sh up && LAB_NAME=lf_perc tools/lab_env.sh build'

# lf_perc 내부에서 ROS 설치 환경을 source한 뒤 실행
export LAB_NAME=lf_perc BENCH_DOMAIN_BASE=70 ROS_DOMAIN_ID=75
export LF_PARAMS=/ws/src/line_follower/config/rule.yaml
w=experiments/results/lead/perception_work
python3 experiments/bench.py "$w"/tiles/maps/tile_04[0-9].sdf \
  --follower experiments/user_base/run_split.py --off 0.12 --jobs 2 \
  --output "$w/tiles_bench" --profile 'v9=--params-file /ws/experiments/isaac/params/v9_raw.yaml'
bash "$w/gazebo_pairs.sh"
python3 experiments/bench.py "$w"/collision_only/hillv_000{1,3}.sdf \
  --follower experiments/user_base/run_split.py --off 0.12 --jobs 2 \
  --output "$w/collision_only_bench" --profile 'v9=--params-file /ws/experiments/isaac/params/v9_raw.yaml'

# 호스트의 지정된 환경으로 오프라인 검사
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
w=experiments/results/lead/perception_work
export PYTHONPATH=src/line_follower
"$p" -m pytest -q src/line_follower/test
"$p" -m pytest -q experiments/eval/test_deck_far_eval.py experiments/eval/test_hill_zone_eval.py \
  experiments/worlds/test_gen_tiles.py
"$p" experiments/worlds/gen_tiles.py --n 60 --out "$w/tiles_fixed"
"$p" experiments/worlds/gen_tiles.py --n 60 --prefix hillv --p-hill 1 --hill-height 0.03-0.11 \
  --out "$w/hills_fixed"
for suite in hills tiles; do
  mapfile -t candidate < "$w/deck_${suite}_candidate.txt"
  mapfile -t baseline < "$w/deck_${suite}_baseline.txt"
  "$p" experiments/eval/deck_far_eval.py "${candidate[@]}" --baseline "${baseline[@]}" \
    --jobs 3 --out "$w/deck_${suite}_full.json"
done
```

산출물과 벤치 보조 스크립트는 로컬 `experiments/results/lead/perception_work/`에 있다. 공식 트랙 신규 완주 시험과 Isaac 실행은 안 돌림.

지정 단위 테스트 121개와 평대·생성기 검사 6개를 한 번에 실행해 127개가 통과했다. 추가 평가·생성기·정적 정책·원본 검사 테스트는 `plan_cases` 358맵을 로컬로 생성한 뒤 17개 통과했다. `colcon` 랩 빌드는 9패키지 완료, `sha256sum -c SHA256SUMS`는 원본 12개 통과다.

## 2026-12-01 언덕 통과 단계별 진단

`dev/two-track`의 `6c5f66c`까지 병합했다. 판단의 지도 입력은 raw다. 오도메트리 미끄러짐 벤치는 중단했고 V3 0062는 보류했다. 램프 폭 보정은 생성기 `--narrow-adjacent-ramps`로 옮겼다. 옵션을 끈 상태로 다시 생성한 `tiles60`의 SDF·STL·JSON 180개가 기존 생성본과 바이트 단위로 일치했다. 옵션을 켠 10맵 스모크에서는 6개 SDF에서 램프 폭이 바뀌었다.

### V9 로그 측정

`climb_tiles/A*` 중 이용 가능한 58개와 `hillview_tiles/VA_*` 30개를 사용했다. `A2_tile_041`, `A2_tile_054`의 기준 로그는 없었다. 맵 JSON의 경사로 길이와 축 위치를 기준으로 오르막, 오르막 끝, 평대, 평대 끝, 내리막, 내리막 끝을 분류했다. 전환은 경계 앞뒤 1.5 cm 안의 모든 사용 프레임, 그 외는 4프레임마다 집계했다. 램프 축에서 18 cm 이내이고 진행 방향과 램프 축의 차이가 35° 이내인 주행만 평가했다.

정답은 카메라 화면 및 램프 표면 가림을 통과하는 5 mm 간격 잉크 중심점이다. 시야는 Isaac 카메라 보정값과 맵 높이로 복원한 근사치다. 2 cm 허용오차로 프레임에 수용되어 양성으로 쓴 칸의 정밀도, 실제 보이는 선의 쓰기 재현율, 갱신 직후 지도 재현율을 셌다. 같은 칸이 여러 프레임에서 다시 받아들여지면 각 프레임에 센다. 앞길 길이는 정답 경로를 1 cm마다 따라가며 3 cm 넘는 지도 공백의 시작점까지 잰다(최대 1.50 m). 평가만 맵 정답을 읽는다.

#### 가변 언덕 30회

각 거리 칸은 정밀도 / 쓰기 재현율 / 누적 지도 재현율(%)이다. 앞길은 p10 / 중앙값(m)이다.

| 단계 | 프레임 | 앞길 | 0.31–0.36 | 0.36–0.50 | 0.50–0.70 | 0.70–1.00 | 1.00–1.30 | 1.30–1.60 | 1.60–1.90 | 1.90–2.20 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 오르막 | 435 | 0.37 / 0.46 | 90.9 / 86.5 / 100.0 | 92.6 / 10.2 / 71.4 | 100.0 / 0.0 / 42.4 | — / 0.0 / 39.6 | — / 0.0 / 27.2 | — / 0.0 / 20.2 | — / 0.0 / 20.6 | — / 0.0 / 24.2 |
| 오르막 끝 | 131 | 0.38 / 0.39 | 96.8 / 100.0 / 100.0 | 93.8 / 15.6 / 51.8 | — / 0.0 / 25.3 | — / 0.0 / 32.0 | — / 0.0 / 31.6 | — / 0.0 / 21.3 | — / 0.0 / 36.8 | — / 0.0 / 45.8 |
| 평대 | 354 | 0.38 / 1.27 | 96.9 / 85.1 / 100.0 | 97.3 / 75.7 / 86.1 | 98.9 / 63.5 / 69.3 | 99.0 / 54.0 / 72.2 | 96.8 / 35.8 / 57.1 | — / 0.1 / 23.2 | — / 0.0 / 18.6 | — / 0.0 / 0.0 |
| 평대 끝 | 99 | 0.95 / 1.03 | 99.3 / 98.1 / 100.0 | 99.1 / 22.1 / 97.2 | 98.3 / 15.0 / 92.8 | 97.4 / 6.2 / 61.1 | 99.0 / 3.7 / 45.6 | — / 0.0 / 55.6 | — / — / — | — / — / — |
| 내리막 | 337 | 0.59 / 0.92 | 99.1 / 100.0 / 100.0 | 99.2 / 14.3 / 93.8 | — / 0.0 / 75.4 | — / 0.0 / 52.2 | — / 0.0 / 42.6 | — / — / — | — / — / — | — / — / — |
| 내리막 끝 | 99 | 0.51 / 0.73 | 99.3 / 100.0 / 100.0 | 99.5 / 14.4 / 93.7 | — / 0.0 / 55.0 | — / 0.0 / 47.2 | — / — / — | — / — / — | — / — / — | — / — / — |

#### tiles60 58회

각 거리 칸은 정밀도 / 쓰기 재현율 / 누적 지도 재현율(%)이다. 앞길은 p10 / 중앙값(m)이다.

| 단계 | 프레임 | 앞길 | 0.31–0.36 | 0.36–0.50 | 0.50–0.70 | 0.70–1.00 | 1.00–1.30 | 1.30–1.60 | 1.60–1.90 | 1.90–2.20 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 오르막 | 523 | 0.47 / 0.67 | 100.0 / 87.2 / 100.0 | 98.7 / 9.1 / 93.4 | 94.4 / 0.2 / 66.5 | 86.6 / 0.1 / 22.4 | — / 0.0 / 20.1 | — / 0.0 / 25.4 | — / 0.0 / 25.0 | — / 0.0 / 12.4 |
| 오르막 끝 | 148 | 0.38 / 0.45 | 100.0 / 100.0 / 100.0 | 100.0 / 8.8 / 59.1 | — / 0.0 / 5.3 | — / 0.0 / 14.1 | — / 0.0 / 20.4 | — / 0.0 / 26.0 | — / 0.0 / 15.6 | — / — / — |
| 평대 | 504 | 0.46 / 1.25 | 99.7 / 82.2 / 100.0 | 99.8 / 80.2 / 89.5 | 99.4 / 73.8 / 73.9 | 99.0 / 66.3 / 77.0 | 96.5 / 38.2 / 59.0 | — / 0.1 / 21.0 | — / 0.0 / 16.1 | — / — / — |
| 평대 끝 | 148 | 0.96 / 1.04 | 100.0 / 98.3 / 100.0 | 98.7 / 24.3 / 100.0 | 98.2 / 23.9 / 100.0 | 92.7 / 13.1 / 66.9 | 94.2 / 7.7 / 43.2 | — / — / — | — / — / — | — / — / — |
| 내리막 | 509 | 0.64 / 0.90 | 99.1 / 100.0 / 100.0 | 99.1 / 13.4 / 100.0 | — / 0.0 / 81.1 | — / 0.0 / 53.4 | — / 0.0 / 31.5 | — / — / — | — / — / — | — / — / — |
| 내리막 끝 | 146 | 0.52 / 0.59 | 99.1 / 100.0 / 100.0 | 99.2 / 13.2 / 99.8 | — / 0.0 / 53.7 | — / 0.0 / 30.6 | — / — / — | — / — / — | — / — / — | — / — / — |

### 원인과 기본 꺼짐 후보

- 오르막과 오르막 꼭대기에서 먼저 생기는 제약은 0.36 m 시야 컷이다. 가변 언덕의 오르막 끝 프레임은 131장이고, 이 단계에서 앞길 길이의 중앙값은 0.39 m였다. 원본 검증 카메라에서 이 3 cm 전환 폭의 오르막 끝은 2장뿐이었다. 기존 `crest_guard`와 현재 설정의 평대 끝 1° 보호를 유지했다. 오르막 전환 로직은 이번 증거로 변경하지 않았다.
- 평대의 기존 추정은 고도에서 구한 오르막 길이를 평대 길이와 전환 지연 계산에 함께 쓴다. 오르막 길이가 작게 추정되면 평대 끝에 같은 오차가 두 번 반영될 수 있다. `deck_length_prior.yaml`의 `deck_ramp_len_prior: 0.44`는 이 과제 규격의 44 cm 오르막·평대 길이를 쓴다. 가변 언덕 229프레임에서 끝 위치 절대오차 p90은 7.98→1.94 cm, `tiles60` 370프레임에서는 5.96→1.03 cm였다. 가변 언덕의 경사각 오차 p90은 0.12°, 평대 고도 오차 p90은 0.62 cm였다. 실물에 적용할 때는 해당 램프 길이가 전제다.
  - 같은 검증 영상 55장(31맵)에 각 3개의 동일한 오차 표본을 적용해 평대 끝 계산만 비교했다. 0.31–0.36 m 정밀도/재현율은 0.972/0.817→0.979/0.891, 0.36–0.50 m는 0.919/0.906→0.957/0.939였다. 0.50–0.70 m 재현율은 0.930→0.906, 0.70–1.00 m는 0.943→0.933으로 줄었고, 1.00–1.30 m는 0.697로 같았다. 평대 끝 오차 보정의 이득은 근거리에서 확인됐으며 1.3 m 너머 확장의 근거는 추가되지 않았다.
- 가변 언덕 내리막의 고도 편향은 3–5/5–8/8–11 cm 그룹에서 -0.61/-0.70/-0.84 cm, 절대오차 p90은 0.71/0.83/1.13 cm였다. `descent05.yaml`은 충분히 기울어진 내리막에서 기존 IMU 바닥 모델의 범위를 0.36→0.50 m로 늘린다. 홀드아웃 63장의 0.36–0.50 m 정밀도/재현율은 오차 없이 1.000/0.989였다. 고도 ±1 cm 각각 주입 시 0.998/0.972와 0.984/0.982였다. 0.70 m 확장의 추가 구간(0.50–0.70 m)은 같은 고도 오차에서 0.824/0.737과 0.733/0.699였다. 재현율은 해당 오프라인 투영의 유효 마스크 안에서 측정했다. 내리막 끝의 필터 전환 자체는 따로 검증하지 않았다.
- 두 후보는 독립 오버레이다. 후보의 지도 선행 길이와 폐루프 완주율은 안 돌림. 보고된 선행 길이는 기존 V9이다.

### 실행 기록

이 절의 `hill_phase_eval` / `hillpack_*` 도구는 2026-12-05 언덕 삭제로 제거됨

단위·평가 테스트 162개 통과. 기준 클립은 가변 언덕 30/30회, `tiles60` 43/58회에서 언덕에 닿았다. 단계별 원시 집계와 프레임 수는 `hill_phase_{tiles,var}_final.json`에 남겼다.

```bash
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
b=/home/rvlab/26_robotprogramming_project/experiments/results/lead
w=experiments/results/lead/perception_work
m=/home/rvlab/26_robotprogramming_project/experiments/worlds/suites
export PYTHONPATH=src/line_follower
a=()
for r in "$b"/climb_tiles/A[12]_tile_*; do
  if [[ -s "$r/perception_log/meta.json" && -s "$r/result.json" ]]; then a+=("$r"); fi
done
"$p" experiments/eval/hill_phase_eval.py "${a[@]}" --jobs 4 --out "$w/hill_phase_tiles_final.json"
"$p" experiments/eval/hill_phase_eval.py "$b"/hillview_tiles/VA_hillv_* --jobs 4 --out "$w/hill_phase_var_final.json"
"$p" experiments/eval/hill_deck_replay.py --maps "$m/decoy1000_val/maps" --diagnostics "$w/hill_phase_tiles_final.json"
"$p" experiments/eval/descent_view_offline.py --suites "$m" --max-frames 160 --tol 4
"$p" experiments/eval/descent_view_offline.py --suites "$m" --split test --tol 4
"$p" -m pytest -q src/line_follower/test experiments/eval/test_hill_phase_eval.py \
  experiments/eval/test_deck_far_eval.py experiments/eval/test_hill_zone_eval.py experiments/worlds/test_gen_tiles.py
```

## 언덕 인지 2차 오프라인 개선

### 오르막 끝 시야

`crest_up062.yaml`은 오르막 끝 추정 위치의 ±8 cm 안에서만 전방을 최대 0.62 m까지 본다. 주행 거리와 등판을 알아차리기 전 고도로 정상까지의 거리를 계산한다. 지면은 오르막·평대·내리막을 잇고, 카메라를 기울여 투영하되 지도에 쓰는 거리는 수평 거리로 유지한다. 현재 프레임의 가까운 선으로 확장 영역의 횡폭을 제한한다. 가까운 선이 불분명하면 확장을 생략한다. 확장한 칸에는 추가만 허용하므로 이 관측으로 기존 선을 지우지 않는다.

실제 `decoy1000` 영상에서 GT 정상 위치를 고정한 검사는 넓은 단순 투영의 오검출을 확인했다. `decoy_0955`에서는 카메라 중앙 근처에도 비잉크 칸이 생겨 횡폭 고정과 블랙햇만으로는 부족했다. 가까운 선의 관측 위치·방향을 쓰도록 바꾼 뒤 다음과 같이 측정했다. 거리 0.36–0.62 m, 잉크 2 cm 허용오차다. GT 정상 위치 및 ±2 cm 교란값을 비교한 정지 영상이고, 네 시험 영상은 오류 진단에도 사용했다.

| 데이터 | V9 적중 | 넓은 투영 정밀도·적중 | 가까운 선으로 제한한 정밀도·적중 |
|---|---:|---:|---:|
| 검증 2장 | 0/104 | 322/322 · 91/104 | 200/200 · 52/104 |
| 시험 4장 | 0/164 | 446/621 · 132/164 | 99/99 · 45/164 |
| 시험 4장, 정상 위치 -2 cm | 0/164 | 457/598 · 129/164 | 128/128 · 51/164 |
| 시험 4장, 정상 위치 +2 cm | 0/164 | 394/637 · 133/164 | 72/72 · 33/164 |

합성 지도 재생은 원본 V9 마스크와 자세를 유지하고 추가 구간만 맵 정답으로 그린 무그림자 카메라 영상에서 추출했다. 정상 위치는 런타임과 같은 트래커로 추정했다. 추가 칸 경로 길이는 이 조건에서의 반사실 평가다.

| V9 로그 | 오르막 끝 프레임 | 앞길 p10 / 중앙값, V9 → 후보 | 0.50–0.70 m 신규·갱신 양성 칸 정밀도 | 누적 지도 재현율 |
|---|---:|---:|---:|---:|
| 가변 언덕 30회 | 131 | 0.38 / 0.39 → 0.38 / 0.61 m | 96.8% (955칸) | 25.6 → 55.1% |
| tiles60 58회 | 148 | 0.38 / 0.45 → 0.58 / 0.62 m | 100.0% (131칸) | 5.3 → 46.1% |

가변 언덕의 하위 10% 앞길은 여전히 0.38 m였다. 실제 원본 영상 6장만으로 전체 주행의 같은 이득을 확인할 수 없다.

### 평대 근거리와 중거리

같은 55장·오차 표본 3개에서 전체 길이 사전값 적용으로 잃은 0.50–1.00 m 기준선 적중점 355개 중 348개가 후보의 유효 마스크 안에 있었다. 지면 꺾임 위치를 바꾼 투영과 잉크 판정에서 손실이 발생했다. 경사와 44 cm로 높이까지 보정하면 0.70–1.00 m 재현율이 89.61%로 더 떨어졌다. `deck_prior_near050.yaml`은 두 모델로 각각 검출한 뒤 0.50 m 이내에만 길이 사전값 결과를 쓴다. 0.475–0.525 m 경계 적중은 V9 1,320/1,407, 전체 길이 사전값 1,300/1,407, 근거리 적용 1,320/1,407이었다.

| 거리 | V9 정밀도 / 재현율 | 전체 길이 사전값 | 근거리만 적용 |
|---|---:|---:|---:|
| 0.31–0.36 m | 97.15 / 81.69% | 97.90 / 89.12% | 97.90 / 89.12% |
| 0.36–0.50 m | 91.88 / 90.56% | 95.72 / 93.92% | 95.72 / 93.92% |
| 0.50–0.70 m | 90.47 / 93.02% | 91.48 / 90.59% | 90.47 / 93.02% |
| 0.70–1.00 m | 98.98 / 94.27% | 98.58 / 93.25% | 98.98 / 94.27% |
| 1.00–1.30 m | 86.26 / 69.65% | 86.29 / 69.65% | 86.26 / 69.65% |

평대 프레임에서 두 번 투영한다. 실물 처리 시간은 안 돌림.

### 평대 원거리

`deck_far_connected.yaml`은 기존 `hillview.yaml`의 넓은 시야에서 1.30 m 밖의 잉크를 근거리와 연결된 성분으로 제한한다. 1 cm 반경 닫힘 연산은 끊긴 검출을 연결하는 데만 쓰고, 지도에는 원래 검출된 칸만 쓴다. 약한 원거리 음성 관측도 제외된다. 기존 확장 로그의 같은 프레임을 재생했으며, 앞서 V9와 짝지어 낸 교집합 정밀도와 집계 분모가 다르다.

| 같은 확장 로그 | 프레임 | 1.30–1.60 m 신규 칸 | 정밀도 | 공통 창 재현율 |
|---|---:|---:|---:|---:|
| 가변 언덕 30회 | 1,028 | 3,234 → 2,651 | 68.65 → 70.92% | 3.56 → 2.99% |
| tiles60 58회 | 1,735 | 4,859 → 4,350 | 72.81 → 72.99% | 2.39 → 2.40% |

연결 조건은 가변 언덕의 거짓 칸 1,014개를 771개로 줄였고, 참 칸도 2,220개에서 1,880개로 줄였다. 비연결 성분 제거만으로 원거리 품질 문제가 충분히 해소됐다는 근거는 없다.

### 재현과 인계

이 절의 `hill_phase_eval` / `hillpack_*` 도구는 2026-12-05 언덕 삭제로 제거됨

Isaac 짝 비교는 기존 `v9_raw.yaml` 위에 `crest_up062.yaml`과 `deck_prior_near050.yaml`을 각각 얹어 두 효과를 먼저 분리하고, 그다음 `crest_and_near_deck.yaml`로 조합을 비교한다. `deck_far_connected.yaml`의 비교 기준은 원거리 확장을 이미 켠 `hillview.yaml`이다. 같은 2.2 m × ±1.2 m 그리드에서 탐색용으로 비교할 수 있다. 세 옵션은 기본 꺼짐이다. 이번 라운드 Isaac 폐루프는 안 돌림.

```bash
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
w=experiments/results/lead/perception_work
b=/home/rvlab/26_robotprogramming_project/experiments/results/lead
m=/home/rvlab/26_robotprogramming_project/experiments/worlds/suites
export PYTHONPATH=src/line_follower
mapfile -t tiles < "$w/deck_tiles_baseline.txt"
"$p" experiments/eval/hill_phase_eval.py "$b"/hillview_tiles/VA_hillv_* --jobs 4 \
  --synthetic-crest .62 --out "$w/crest62_anchor_var.json"
"$p" experiments/eval/hill_phase_eval.py "${tiles[@]}" --jobs 4 \
  --synthetic-crest .62 --out "$w/crest62_anchor_tiles.json"
for split in val test; do
  "$p" experiments/eval/crest_camera_eval.py --suites "$m" --split "$split"
done
"$p" experiments/eval/hill_deck_replay.py --maps "$m/decoy1000_val/maps" \
  --diagnostics "$w/hill_phase_tiles_final.json"
for suite in hills tiles; do
  mapfile -t runs < "$w/deck_${suite}_candidate.txt"
  "$p" experiments/eval/deck_far_eval.py "${runs[@]}" --jobs 4 \
    --deck-far-connected --out "$w/deck_${suite}_connected.json"
done
"$p" experiments/eval/descent_view_offline.py --suites "$m" --split test --max-frames 63 --tol 4
"$p" -m pytest -q src/line_follower/test experiments/eval/test_hill_phase_eval.py \
  experiments/eval/test_deck_far_eval.py experiments/eval/test_hill_zone_eval.py experiments/worlds/test_gen_tiles.py
"$p" experiments/worlds/gen_tiles.py --n 60 --out "$w/tiles_round2_default"
```

단위·평가 테스트 165개가 통과했다. `tiles60` 기본 생성물 180개는 기존과 바이트 단위로 일치했다.

## 3차 · 오르막 끝 하위 구간, 평대 CPU, Gazebo 짝 비교

### 오르막 끝 게이트

가변 언덕 V9 로그 30회에서 오르막 끝 ±1.5 cm에 해당하는 131프레임을 검사했다. 원본 로그 마스크를 유지하고 확장 관측만 맵 JSON을 그린 합성 영상으로 투영했다. 기존 Isaac 로그에서 원시 IMU 각도를 읽을 수 없어 램프 기하로 피치 게이트를 재현했다.

| 처음 막힌 조건 | 전체 131프레임 | 앞길 p10 0.38 m 이하 18프레임 |
|---|---:|---:|
| 트래커 정상 추정 없음 | 26 | 6 |
| 정상 추정 거리 절댓값 > 8 cm | 0 | 0 |
| 차체 피치 < −1° | 0 | 0 |
| 가까운 선에서 통로 추정 실패 | 9 | 4 |
| 새로 유효해진 칸 없음 | 11 | 6 |
| 새 유효 칸에 검출 잉크 없음 | 0 | 0 |
| 검출 잉크를 지도 갱신에 전달 | 85 | 2 |

기존 0.62 m 후보와 그 후보가 V9의 유효·빈 칸에도 잉크만 추가하도록 한 변형은 둘 다 p10 / 중앙값 **0.38 / 0.61 m**였다. 두 조건의 0.50–0.70 m 정밀도는 **924/955 (96.75%)**, 누적 지도 재현율은 **2,132/3,866 (55.15%)**로 같았다. 새 유효 칸 조건을 완화해도 하위 구간에 쓸 선이 생기지 않아 변형은 합성 평가 도구에만 남겼다.

추정이 없던 26프레임은 모두 트래커가 이미 `descent` 상태였다. 하위 구간의 6장 중 4장은 단일 언덕 `hillv_0004`에 있었고, 정상 통과 5.13–5.23초 전부터 `descent`가 유지됐다. 같은 합성 재생에서 0.30 m 평지 주행 후 고도를 초기화해도 게이트 수는 같았다. 내리막 상태에서 필터 피치가 +3°를 넘으면 새 오르막을 시작하는 오프라인 변형은 추정 없음 26 → 12프레임, 거리 게이트 실패 0 → 14프레임으로 옮겼고, 지도에 전달된 관측은 85프레임으로 같았다. 세 변형 모두 p10 0.38 m였다.

### 평대 투영

평대 근거리 후보가 기존 프로파일과 같은 높이를 갖는 행의 투영을 공유한다. 높이가 다른 행만 다시 투영하고, 각 검출기는 기존과 같은 전체 BEV에서 계산한다. `decoy1000` 검증 영상 55장(31맵, 프레임당 오차 표본 3개)에서 기존 전체 투영 두 번과 선·유효 마스크가 비트 단위로 일치했다. 0.36–0.50 m 재현율 **93.92%**, 0.50–0.70 m **93.02%**, 0.70–1.00 m **94.27%**를 재현했다.

기존 Isaac 영상 3개를 호스트에서 CPU로 재생했다. 네 설정의 실행 순서를 같은 영상 프레임 안에서 교대했다. OpenCV 4.13.0 및 OpenBLAS를 1스레드로 제한했고, 영상 디코딩을 제외한 인지 단계와 지도 갱신의 스레드 CPU 시간을 쟀다. 영상마다 처음 30장은 제외했다. 측정 시작 호스트 1분 부하는 75.25였다.

| 설정 | 전체 3,986프레임 p50 / p95 (ms) | 오르막 끝 11프레임 | 트래커 평대 126프레임 |
|---|---:|---:|---:|
| V9 | 5.563 / 8.096 | 2.327 / 2.507 | 3.527 / 5.705 |
| 오르막 끝 0.62 m | 5.582 / 8.069 | 4.779 / 5.580 | 3.663 / 5.661 |
| 평대 근거리, 전체 투영 두 번 | 5.596 / 8.133 | 2.493 / 3.190 | 5.103 / 7.955 |
| 평대 근거리, 같은 행 투영 공유 | 5.583 / 8.025 | 2.293 / 2.734 | 4.147 / 6.886 |

평대 두 투영의 계산을 공유해 해당 프레임 p50이 **18.7%**, p95가 **13.4%** 줄었다. 오르막 끝 확장은 해당 프레임 p95에 약 3.1 ms를 더했다. Jetson 측정은 안 돌림.

### 폐루프 조건

`v9_raw` 위에 `crest_up062` 또는 `crest_deck_descent`를 오버레이했다. 조합은 오르막 끝 0.62 m, 평대 0.50 m 이내에만 0.44 m 길이 사전값 적용, 내리막 0.50 m다. `tiles60`의 40–49 중 언덕이 있는 8맵과 `hills_var60`의 40–49 10맵에 같은 이탈 기준 0.12 m를 적용했다. Gazebo CPU 컨테이너 `lf_perc`에서 `BENCH_DOMAIN_BASE=70 ROS_DOMAIN_ID=75`, 동시 실행 두 개, `LF_PARAMS=/ws/src/line_follower/config/rule.yaml`을 사용했다.

기존 랩 컨테이너가 카메라 렌더링에 RTX 3090을 쓰는 것을 확인해 첫 배치를 중단했다. 같은 컨테이너에서 Mesa만 강제한 시도는 EGL 기동 중 실패했다. 기존 컨테이너를 보존하고 GPU·DRM 장치 없이 같은 이미지로 `lf_perc`를 만들었다. 렌더러 로그에서 **Mesa llvmpipe (LLVM 20.1.2, 256 bits)**를 확인하고 54회 비교를 새로 시작했다. 판정은 CPU 재실행 로그만 사용했다. Isaac 폐루프는 안 돌림.

카메라에서 실제로 나온 BEV 검출과 기록된 오도메트리로 지도를 재생했다. Gazebo 정답 `/world` 궤적은 시뮬레이션 절대 시각으로 프레임에 맞추고, 맵 JSON과 함께 시작 자세 기준 odom 좌표로 변환했다. 이 정답은 채점에만 사용했다. 시야 분모는 프레임 차체 피치와 맵으로 투영한 잉크 표본 중 램프에 가리지 않는 점이다. 센서 중심 높이는 맵 지면으로 근사했다. 정밀도와 재현율은 2 cm 공차다. 누적 지도 재현율에는 앞선 프레임의 관측도 포함된다.

### Gazebo 완주와 최대 도달

54회 모두 결과, 정답 궤적, 카메라 인지 로그를 남겼다. 시작 환경은 `ROS_DOMAIN_ID=75`였고 실행 워커의 격리 도메인은 70·71이었다. 표에는 **완주 수 · 최대 도달 거리 평균 / 중앙값(m)**을 적었다.

| 맵 | V9 | 오르막 끝 0.62 m | 조합 |
|---|---:|---:|---:|
| tiles60 | 1/8 · 6.153 / 4.937 | 1/8 · 6.561 / 6.062 | 1/8 · 6.272 / 4.551 |
| hills_var60 | 2/10 · 8.480 / 9.488 | 3/10 · 9.080 / 10.165 | 1/10 · 7.306 / 8.169 |
| 합계 | 3/18 · 7.446 / 6.692 | 4/18 · 7.960 / 7.816 | 2/18 · 6.846 / 5.838 |

| 짝 비교, 전체 18맵 | 완주 추가 / 손실 | 최대 도달 차이 평균 / 중앙값(m) | 정확 McNemar p | Fisher p |
|---|---:|---:|---:|---:|
| V9 → 오르막 끝 | +1 / −0 | +0.515 / +0.009 | 1.000 | 1.000 |
| V9 → 조합 | +1 / −2 | −0.599 / +0.000 | 1.000 | 1.000 |
| 오르막 끝 → 조합 | +1 / −3 | −1.114 / −0.007 | 0.625 | 0.658 |

오르막 끝 후보만 켰을 때 `hillv_0043`에서 11.696 m 이탈이 11.958 m 완주로 바뀌었다. 조합은 `tile_045`를 추가로 완주했으나 V9가 완주한 `tile_041`, `hillv_0044`를 잃었다. 각 맵과 두 맵 세트의 개별 p값은 `round3/pairs_cpu.log`에 있다. 지도 지표의 변화에도 불구하고 이 표본에서 완주 개선 근거는 부족하다.

### 실제 카메라 · tiles60

세 설정 모두 해당 단계에 도달한 맵의 교집합이다. 각 셀의 차례는 **프레임 수 · 앞길 p10 / 중앙값(m) · 정밀도 / 즉시 재현율 / 누적 지도 재현율(%)**이다. 같은 맵이라도 설정에 따라 실제 관측 시각·자세는 달랐다. 전체 거리 구간과 맵별 분모는 `round3/phase_cpu_tiles_0[1-3].json`의 집계에 있다.

| 단계 · 거리(m) | 공통 맵 | V9 | 오르막 끝 0.62 m | 조합 |
|---|---:|---:|---:|---:|
| 오르막 · 0.31–0.70 | 5 | 42 · 0.98 / 1.15 · 88.0 / 44.0 / 100.0 | 46 · 0.99 / 1.16 · 85.5 / 41.8 / 100.0 | 45 · 1.00 / 1.16 · 84.6 / 38.2 / 100.0 |
| 오르막 끝 · 0.50–0.70 | 4 | 9 · 0.90 / 0.96 · 100.0 / 18.6 / 100.0 | 10 · 0.93 / 0.95 · 100.0 / 18.8 / 100.0 | 10 · 0.93 / 0.95 · 100.0 / 19.0 / 100.0 |
| 평대 · 0.36–0.50 | 5 | 42 · 0.84 / 1.17 · 99.4 / 55.9 / 100.0 | 39 · 0.82 / 1.04 · 97.5 / 60.1 / 100.0 | 35 · 0.80 / 1.08 · 96.7 / 65.6 / 100.0 |
| 내리막 시작 · 0.36–0.50 | 4 | 11 · 1.15 / 1.17 · 100.0 / 53.6 / 100.0 | 9 · 1.11 / 1.17 · 100.0 / 52.9 / 100.0 | 6 · 1.16 / 1.17 · 85.9 / 35.0 / 100.0 |
| 내리막 · 0.36–0.50 | 5 | 46 · 0.83 / 0.94 · 100.0 / 36.7 / 100.0 | 49 · 0.73 / 0.89 · 100.0 / 33.7 / 100.0 | 43 · 0.83 / 0.96 · 96.5 / 39.6 / 100.0 |
| 내리막 끝 · 0.31–0.70 | 3 | 5 · 0.77 / 0.79 · 100.0 / 21.6 / 100.0 | 7 · 0.69 / 0.79 · 88.3 / 21.6 / 97.3 | 9 · 0.74 / 0.80 · 89.2 / 48.8 / 100.0 |

### 실제 카메라 · hills_var60

같은 방식으로 세 설정이 모두 해당 단계에 도달한 맵을 비교했다. 전체 거리별 집계는 `round3/phase_cpu_var_0[1-3].json`에 있다.

| 단계 · 거리(m) | 공통 맵 | V9 | 오르막 끝 0.62 m | 조합 |
|---|---:|---:|---:|---:|
| 오르막 · 0.31–0.70 | 6 | 42 · 0.00 / 0.88 · 51.0 / 30.6 / 74.4 | 44 · 0.00 / 0.99 · 48.5 / 28.1 / 74.7 | 43 · 0.00 / 0.89 · 62.7 / 27.6 / 81.5 |
| 오르막 끝 · 0.50–0.70 | 3 | 7 · 0.23 / 0.24 · 73.9 / 11.7 / 100.0 | 12 · 0.15 / 0.16 · 93.8 / 47.5 / 100.0 | 5 · 0.17 / 0.19 · 100.0 / 3.8 / 100.0 |
| 평대 · 0.36–0.50 | 6 | 40 · 0.00 / 0.85 · 70.6 / 49.3 / 86.7 | 39 · 0.00 / 0.93 · 59.9 / 40.1 / 81.7 | 50 · 0.00 / 0.67 · 80.0 / 55.6 / 87.6 |
| 내리막 시작 · 0.36–0.50 | 4 | 8 · 0.00 / 0.94 · 50.5 / 32.6 / 69.5 | 6 · 0.43 / 0.90 · 33.3 / 27.8 / 80.6 | 10 · 0.00 / 0.89 · 40.2 / 29.3 / 75.5 |
| 내리막 · 0.36–0.50 | 5 | 44 · 0.00 / 0.72 · 67.9 / 30.1 / 83.6 | 46 · 0.00 / 0.71 · 58.1 / 26.3 / 80.2 | 44 · 0.00 / 0.72 · 58.7 / 33.1 / 81.4 |
| 내리막 끝 · 0.31–0.70 | 4 | 7 · 0.29 / 0.56 · 59.6 / 12.3 / 54.0 | 8 · 0.00 / 0.49 · 33.2 / 6.9 / 36.5 | 9 · 0.00 / 0.51 · 24.9 / 11.3 / 46.6 |

가변 언덕의 공통 오르막 끝 3맵에서 0.62 m 확장은 0.50–0.70 m 즉시 재현율을 11.7 → 47.5%로 올렸다. 정밀도는 93.8%(362/386칸)였고, 로봇 바로 앞부터 연속된 지도 경로의 p10은 0.23 → 0.15 m였다. 조합의 같은 구간은 6칸으로 정밀도 100%를 기록했으며 즉시 재현율은 3.8%였다. 두 맵 세트 모두 조합의 평대 근거리 즉시 재현율은 올랐고, 가변 언덕의 내리막 끝 정밀도는 59.6 → 24.9%로 떨어졌다. 기본 채택은 보류한다.

### 3차 실행 명령

이 절의 `hill_phase_eval` / `hillpack_*` 도구는 2026-12-05 언덕 삭제로 제거됨

```bash
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
w=experiments/results/lead/perception_work
r="$w/round3"
b=/home/rvlab/26_robotprogramming_project/experiments/results/lead
m=/home/rvlab/26_robotprogramming_project/experiments/worlds/suites
export PYTHONPATH=src/line_follower OPENBLAS_NUM_THREADS=1

"$p" experiments/eval/hill_phase_eval.py "$b"/hillview_tiles/VA_hillv_* \
  --jobs 3 --synthetic-crest .62 --out "$r/crest_gates.json"
"$p" experiments/eval/hill_phase_eval.py "$b"/hillview_tiles/VA_hillv_* \
  --jobs 3 --synthetic-crest .62 --crest-fill-empty --out "$r/crest_fill.json"
"$p" experiments/eval/hill_phase_eval.py "$b"/hillview_tiles/VA_hillv_* \
  --jobs 2 --synthetic-crest .62 --crest-level-reset .30 --out "$r/crest_reset.json"
PYTHONPATH=src/line_follower:experiments/eval "$p" "$r/crest_rearm.py" \
  "$b"/hillview_tiles/VA_hillv_* --jobs 2 --synthetic-crest .62 --out "$r/crest_rearm.json"
"$p" experiments/eval/hill_deck_replay.py --maps "$m/decoy1000_val/maps" \
  --diagnostics "$w/hill_phase_tiles_final.json"
"$p" experiments/eval/hill_cpu_eval.py --maps "$w/tiles/maps" \
  "$b"/v10_video_deck/tile_{014,029,036}

# GPU 장치가 없는 새 lf_perc를 준비한 뒤 소스 빌드
sg docker -c 'docker run -d --init --name lf_perc --user "$(id -u):$(id -g)" \
  -e HOME=/tmp/home -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2 -e CUDA_VISIBLE_DEVICES= \
  --shm-size=1g -v "$PWD:/ws" -w /ws --entrypoint bash rp/ros2:jazzy-lab \
  -c "mkdir -p /tmp/home && exec sleep infinity"'
sg docker -c 'LAB_NAME=lf_perc tools/lab_env.sh up && LAB_NAME=lf_perc tools/lab_env.sh build'
sg docker -c 'docker exec -e BENCH_DOMAIN_BASE=70 -e ROS_DOMAIN_ID=75 -e LAB_NAME=lf_perc \
  -e LF_PARAMS=/ws/src/line_follower/config/rule.yaml lf_perc bash \
  experiments/results/lead/perception_work/round3/llvmpipe.sh'
"$p" experiments/eval/hill_gazebo_pair_eval.py "$r/gazebo_llvmpipe"
for arm in 01 02 03; do
  "$p" experiments/eval/hill_phase_eval.py "$r"/gazebo_llvmpipe/0[1-8]_"$arm" \
    --jobs 2 --out "$r/phase_cpu_tiles_$arm.json"
  "$p" experiments/eval/hill_phase_eval.py "$r"/gazebo_llvmpipe/{09,1[0-8]}_"$arm" \
    --jobs 2 --out "$r/phase_cpu_var_$arm.json"
done

"$p" -m pytest -q src/line_follower/test experiments/eval/test_hill_phase_eval.py \
  experiments/eval/test_deck_far_eval.py experiments/eval/test_hill_zone_eval.py \
  experiments/worlds/test_gen_tiles.py
"$p" experiments/worlds/gen_tiles.py --n 60 --out "$r/tiles_default60"
diff -qr "$w/tiles/maps" "$r/tiles_default60/maps"
(cd src/line_follower_bringup && sha256sum -c SHA256SUMS)
```

`lf_perc`는 `docker run --init --name lf_perc`에 `LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 CUDA_VISIBLE_DEVICES=` 환경과 현재 worktree의 `/ws` 마운트로 기동했다. `llvmpipe.sh`는 ROS와 `/ws/install_lab`을 읽고 아래 명령을 실행했다. `capture_split.py`는 각 주행의 `ROS_LOG_DIR` 부모 밑에 `LF_PERCEPTION_LOG=.../perception_log`를 지정한 뒤 `experiments/user_base/run_split.py`를 exec한다. `hillv_0040`–`hillv_0049` 생성물은 LEAD의 기존 SDF·JSON·STL 사본이다.

```bash
w=experiments/results/lead/perception_work
r="$w/round3"
base='--params-file /ws/experiments/isaac/params/v9_raw.yaml'
python3 experiments/bench.py \
  "$w"/tiles/maps/tile_{041,042,044,045,046,047,048,049}.sdf \
  "$r"/maps/hillv_004[0-9].sdf \
  --profile "v9_raw=$base" \
  --profile "crest_up062=$base --params-file /ws/experiments/isaac/params/crest_up062.yaml" \
  --profile "crest_deck_descent=$base --params-file /ws/experiments/isaac/params/crest_deck_descent.yaml" \
  --follower "$r/capture_split.py" --off 0.12 --jobs 2 --output "$r/gazebo_llvmpipe"
```

### Isaac 이양

다음은 LEAD의 기존 직접 연결 러너에서 쓸 클라이언트 명령이다. GPU 레인·포트·맵·조명 시드를 원래 배치에서 지정하고, 같은 맵과 시드에서 후보 오버레이만 바꾼다. `extra`는 V9 기준에서 빈 배열, 오르막 후보에서 `(--params experiments/isaac/params/crest_up062.yaml)`, 조합 후보에서 `(--params experiments/isaac/params/crest_deck_descent.yaml)`다.

```bash
PYTHONPATH=src/line_follower "$p" experiments/isaac/direct_follower_client.py \
  --split --port "$port" --params src/line_follower/config/rule.yaml \
  --params experiments/isaac/params/v9_raw.yaml "${extra[@]}" \
  --perception-log "$run/perception_log" --stats-json "$run/client_stats.json"
```

3차 변경 뒤 전체 단위·평가 테스트 **169개**가 통과했다. `tiles60` 기본 생성물 **180개**를 새로 만들어 바이트 단위로 대조했고, `line_follower_bringup`의 원본 무결성 검사 **11개**도 통과했다. `dev/two-track`의 `6c5f66c`는 현재 worktree에 포함돼 있다.

## 4차 · 내리막 끝 자세 오차와 오르막 정상 앞길

### 내리막 끝에서 정밀도가 낮아진 이유

3차 CPU Gazebo의 가변 언덕 10맵 × 3설정 인지 로그와 시각이 맞는 정답 궤적을 재생했다. 0.31–0.70 m의 정밀도는 2 cm 공차로 모든 칠해진 선을 채점했다. 내리막 끝(경계 ±1.5 cm)에서 조합이 기록한 **같은 1,257칸**을 비교했다. 기록된 자세로 놓으면 **313/1,257(24.9%)**, 그 칸을 기록된 오도메트리에서 같은 시점의 정답 자세로 강체 변환하면 **1,257/1,257(100.0%)**가 맞았다. 분모와 검출 마스크를 고정했다. 해당 9프레임의 자세 위치 차이 중앙값은 **21.7 cm**, yaw 차이 절댓값 중앙값은 **0.003°**, 고도 오차 중앙값은 **−0.044 cm**였다. 이 전환 표본에서는 칸을 지도에 배치한 위치 오차가 정밀도 하락을 설명했다.

9장 모두 기존 0.50 m 내리막 확장에 해당했다. 촬영 시점 차체 피치는 −10.3°에서 −7.9°였고, 차체가 −3°보다 수평에 가까울 때만 확장을 끄는 조건은 0/9장에 작동했다. 끝 경계를 1.5–10 cm 지난 16장에서도 이 단독 조건은 1장에만 작동했다.

같은 Isaac `decoy1000` 검증 영상에서 정답 자세를 고정하고 높이만 −0.7 cm 교란했다. 0.50 m 확장, 2 cm 공차, 전방 0.31–0.50 m다. 재현율 분모는 카메라에 보이는 잉크 표본이다.

| 단계 | 영상 / 맵 | 정답 높이 정밀도 / 재현율 | −0.7 cm 정밀도 / 재현율 |
|---|---:|---:|---:|
| 내리막 | 51 / 33 | 100.0 / 91.2% | 99.6 / 91.3% |
| 끝 전후 −6~+5 cm | 17 / 13 | 100.0 / 92.3% | 99.6 / 92.3% |

### 전환 가드 후보

`descent05_guarded.yaml`은 `descent_exit_guard`를 켠다. 0.50 m 확장의 조건을 만족하더라도 촬영 시점 피치가 −3°보다 수평에 가깝거나, 추정 고도 8 mm 이하에서 촬영 피치가 필터 피치보다 2° 이상 올라오면 확장을 끈다. 규칙 기본값은 꺼짐이다. Gazebo 마스크 재생에서는 같은 프레임에서 0.36 m보다 먼 입력만 무효로 했다. 7/9개 끝 프레임, 15/16개 끝 이후 프레임, 5/44개 내리막 프레임에 적용됐다. 원본 영상이 없는 주행 로그에서는 짧은 투영을 처음부터 수행할 때의 검출 임곗값 변화를 재현할 수 없다.

| 단계 | 거짓 칸 수, 기존 → 가드 | 정밀도 | 즉시 재현율 | 누적 지도 재현율 |
|---|---:|---:|---:|---:|
| 내리막 | 1,585 → 1,485 | 70.3 → 69.9% | 37.4 → 35.3% | 70.4 → 70.1% |
| 내리막 끝 | 944 → 434 | 24.9 → 29.2% | 11.3 → 8.7% | 46.6 → 46.7% |
| 끝 이후 1.5–10 cm | 1,959 → 414 | 30.5 → 46.6% | 16.6 → 9.2% | 37.3 → 30.0% |

가드는 끝 프레임의 거짓 칸을 54% 줄였다. 같은 구간의 정밀도는 V9의 59.6%보다 낮았고, 끝 이후의 즉시·누적 재현율도 내려갔다. 평가용 옵션으로 남기고 `lf-hillpack` 조합에는 추가하지 않는다.

### 오르막 끝 앞길 감소

3차 지표는 정답 중심선을 로봇 앞 1 cm부터 따라가며 2 cm 이내 지도 셀을 찾고, 3 cm를 넘는 첫 단절에서 멈춘다. 공통 3맵에서 램프 진행 좌표로 구한 시작점은 JSON 중심선과 수치 정밀도 내에서 같았다. 로봇의 종·횡 위치와 yaw를 제한해 다시 1:1로 짝지은 7프레임에서도 앞길 p10 / 중앙값은 **0.226 / 0.240 → 0.146 / 0.160 m**였다.

| 공통 맵 | V9 앞길 중앙값 | 오르막 끝 후보 중앙값 | 전방 0.31–0.70 m 중심선 적중 중앙값, 40점 중 |
|---|---:|---:|---:|
| `hillv_0040` | 0.935 m | 0.960 m | 40 → 40 |
| `hillv_0042` | 0.980 m | 1.040 m | 40 → 40 |
| `hillv_0049` | 0.230 m | 0.160 m | 37.5 → 0 |

하락은 `hillv_0049`에 집중됐다. 0.30 m 이후부터 따로 세어도 이 맵의 중앙 연속 길이는 **0.415 → 0.000 m**였다. 0.50–0.70 m의 기존 재현율은 보이는 모든 잉크를 분모로 삼고, 앞길 지표는 정답 주 경로만 센다. `hillv_0049`에서는 주 경로 적중 자체가 줄었다. 정상 프레임에서 추정·정답 위치 차이의 중앙값은 **2.7 → 8.9 cm**였다. 7개 짝 전체에서 중심선 질의를 로봇 기준으로 현재 오도메트리 자세에 정렬하면 앞길 중앙값은 0.20 → 0.22 m였다. 이 정렬은 과거 프레임의 지도 변형을 복원하지 않는다.

`hillv_0049` 정상 프레임에서는 확장이 양성 칸을 추가하지 않았고, 후보 주행 전체에서 확장 관측 마스크를 제거해 다시 쌓아도 정상 프레임의 앞길 길이는 모두 같았다. 관찰된 차이는 주행마다 쌓인 지도와 자세 이력에서 발생했다. 같은 로그를 재생한 실험으로 후보가 주행 경로에 미친 영향은 확인할 수 없다.

### 실행 명령

이 절의 `hill_phase_eval` / `hillpack_*` 도구는 2026-12-05 언덕 삭제로 제거됨

```bash
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
w=experiments/results/lead/perception_work
m=/home/rvlab/26_robotprogramming_project/experiments/worlds/suites
PYTHONPATH=src/line_follower OPENBLAS_NUM_THREADS=1 "$p" \
  experiments/eval/hill_transition_eval.py "$w"/round3/gazebo_llvmpipe/{09,1[0-8]}_0[1-3] \
  --jobs 3 --out "$w/round4/gazebo.json"
PYTHONPATH=src/line_follower OPENBLAS_NUM_THREADS=1 "$p" \
  experiments/eval/descent_exit_replay.py --maps "$m/decoy1000_val/maps"
PYTHONPATH=src/line_follower "$p" -m pytest -q src/line_follower/test \
  experiments/eval/test_hill_phase_eval.py experiments/eval/test_deck_far_eval.py \
  experiments/eval/test_hill_zone_eval.py experiments/worlds/test_gen_tiles.py
```

단위·평가 테스트 170개가 통과했다. `hill_phase_eval.py`로 가변 언덕 10개 조합 로그를 다시 채점한 JSON은 3차 집계와 바이트 단위로 같았다. 새 Gazebo 또는 Isaac 폐루프는 안 돌림.

## 5차 · lf-hillpack 실패 10건 재생

LEAD 집계에서는 tiles60 58쌍이 V9 48/58, hillpack 42/58이었다. 가변 언덕 24쌍은 21/24, 19/24였다. 합계 69/82 → 61/82에서 후보만 실패 10건, 후보만 성공 2건이며 정확 McNemar p=0.0386이다. 실패 10건의 맵 경로, 시드, 조명·질감, 30 Hz 설정을 짝 로그에서 확인했다.

후보는 모두 `f6e6f34`였고, V9 짝은 `e6a4044` 4건, `ba69707` 2건, `0edfd2b` 1건, `838ec7b` 3건이었다. 두 쪽 모두 `planner=rule`로 시작했으나 이 커밋 사이에서 `RulePlanner`의 경로 재획득 방향 조건과 곡선 복구가 바뀌었다. 지도 갱신 코드도 달랐다. 따라서 이 완주 비교의 p값은 기록된 두 구성의 차이를 나타낸다.

### 실패별 지도 비교

이탈은 끝까지 돌아오지 못한 횡오차 8 cm 초과 구간의 시작, 정지는 최대 진행 위치 1 cm 이내에 처음 도달한 때를 비교 기준으로 삼았다. 각 기준과 그 약 0.10·0.20·0.40 m 전의 동일 진행 위치에서 후보·V9 지도를 재생했다. 지도 적중은 정답 주 경로 전방 최대 0.80 m를 1 cm 간격으로 찍어 2 cm 이내의 선을 확인했다. 앞길 길이는 3 cm를 넘는 첫 단절에서 끊는다. 짝의 주행 자세는 서로 다를 수 있다.

| 후보 / V9 짝 | 보고된 실패와 램프 위치 | 이탈·정지 진입 때 앞길 m, 적중점 V9 → 후보 | 분류 근거 |
|---|---|---|---|
| `K1_tile_017` / `A1_tile_017` | 11.53 m 이탈, 내리막 끝 +8.76 m | 0.26 → 0.22, 75 → 73 | 최초 자세 차이 0.85 m, 정상 확장 첫 쓰기 1.79 m 전. 실패 구간에 두 옵션의 지도 차이 0칸. |
| `K1_tile_031` / `A1_tile_031` | 4.24 m 이탈, 끝 +1.06 m | 0.80 → 0.00, 80 → 33 | 내리막 뒤 곡선 지도 단절. 이탈 약 0.40 m 전에도 80 → 46점이고 위치·yaw 차이는 0.6 cm·3.2°. 제거 재생에서 단절 유지. |
| `K2_tile_031` / `A2_tile_031` | 4.24 m 이탈, 끝 +1.06 m | 0.00 → 0.00, 34 → 35 | 같은 곡선이지만 V9도 같은 위치에 단절이 있었다. 이탈 약 0.40 m 전 48 → 48점. 두 옵션은 실패 구간에서 지도 차이를 남기지 않았다. |
| `K1_tile_036` / `A1_tile_036` | 11.28 m 이탈, 끝 +4.69 m | 0.80 → 0.80, 80 → 80 | 내리막 이후 지도에 주 경로가 남아 있다. 11.08 m의 주변 칠한 선 정밀도 81% → 55%, 두 옵션 제거와 무관한 기록이다. 첫 자세 차이 3.83 m, 정상 확장 5.61 m. |
| `K1_tile_050` / `A1_tile_050` | 4.01 m 이탈, 끝 +1.25 m | 0.80 → 0.00, 80 → 39 | 내리막 뒤 곡선 지도 단절. 이탈 약 0.40 m 전 70 → 31점이고 위치·yaw 차이는 0.1 cm·0.2°. 제거 재생에서 단절 유지. |
| `K2_tile_057` / `A2_tile_057` | 5.50 m 정지, 끝 +1.70 m | 0.80 → 0.80, 80 → 80 | 정지 진입 때 지도 정밀도 양쪽 100%, yaw 차이 60.5°. 첫 자세 차이 1.79 m, 정상 확장 2.86 m. |
| `K2_tile_058` / `A2_tile_058` | 6.88 m 이탈, 오르막 시작 −0.77 m | 0.80 → 0.80, 80 → 80 | 정상·평대 두 옵션 모두 미작동. 이탈 진입 yaw 차이 87.1°. |
| `VK_hillv_0004` / `VA_hillv_0004` | 4.47 m 정지, 오르막 정상 +0.01 m | 0.21 → 0.26, 31 → 30 | 언덕 정상에서 양쪽 모두 짧은 시야. 후보 add-only 두 장에 양성 칸 0개, 평대 상태 7장은 tip 가드 때문에 평대 모델 미적용. 두 옵션의 지도 변경 0건. |
| `VK_hillv_0010` / `VA_hillv_0010` | 12.72 m 이탈, 끝 +1.21 m | 0.00 → 0.00, 28 → 27 | 양쪽 모두 늦은 곡선에 단절. 첫 자세 차이 3.51 m, 정상 확장 10.56 m. 이탈 진입 후보의 주변 칠한 선 정밀도는 90%, V9는 86%. |
| `VK_hillv_0022` / `VA_hillv_0022` | 9.32 m 정지, 오르막 시작 −0.01 m | 0.56 → 0.66, 56 → 66 | 정상·평대 두 옵션 모두 미작동. 직전 0.10 m에서는 두 지도 모두 80/80점, 정지 진입 yaw 차이 41.7°. |

동일 진행 위치에서 위치 차이 3 cm 또는 yaw 차이 10° 초과가 1 cm 간격으로 5점 이어진 첫 위치를 별도로 확인했다. 옵션이 실제 작동한 7건 중 4건에서 두 옵션의 첫 작동 전에 자세 차이가 이미 있었다. 나머지 3건은 위 표의 `tile_031` 두 건과 `tile_050`이다.

### 관측 제거와 평대 마스크 교체

정상부는 후보의 실제 add-only 영역을 지우고 같은 자세·나머지 검출을 사용해 처음부터 다시 지도에 쌓았다. 평대 마스크는 원본 RGB가 없어 같은 카메라 프레임에서 재투영할 수 없었다. 대신 2.5 cm·yaw 5°·필터 피치 0.75° 안의 V9 평대 프레임을 일대일로 고르고, 좌표를 후보 프레임에 맞춰 0.50 m 이내만 바꿨다. 265개 중 260개 평대 관측이 매칭됐다. 나머지 관측은 그대로 두었다.

이 처리는 마지막 평대의 비교 창에서는 7건 모두 30–97칸을 바꿨다. 예를 들어 `K1_tile_031`의 마지막 정상부에서 add-only 제거는 비교 창의 28칸을 없애 앞길을 0.61 → 0.46 m로 줄였다. 그러나 실패 접근의 **40개 지도 스냅샷 모두**, 정상 확장 제거·짝 평대 마스크 교체·두 처리 병행 때 실패 비교 창의 양성 칸 변화는 **0칸**이었다. 이 결과는 해당 지점까지 남은 지도 효과를 검사한다. 기록된 궤적 자체가 바뀌는 폐루프 효과는 측정하지 않았다.

### 같은 입력으로 판단 코드 교차 재생

후보의 같은 기록 지도와 자세를 두 커밋의 `RulePlanner`에 공급했다. 입력과 맵 갱신은 공통으로 유지하고 판단 코드만 바꿨다. 각 프레임에 한 번 재계획하는 CPU 재생이며, 실제 제어 명령과 실행 스케줄은 재현하지 않는다. 아래 값은 이탈·정지 진입 직전 약 1초의 프레임 수다. 경로 길이 5 cm 미만은 경로 없음, 선두 0.60 m 안에서 정답 주 경로와 5 cm 넘게 벌어진 경로는 이탈 경로로 셌다.

| 후보 로그 | 경로 없음, V9 빌드 → 후보 빌드 | 이탈 경로, V9 빌드 → 후보 빌드 |
|---|---:|---:|
| `K1_tile_017` | 0 → 30 / 30 | 0 → 0 |
| `K1_tile_031` | 0 → 30 / 30 | 0 → 0 |
| `K2_tile_031` | 0 → 30 / 30 | 9 → 0 |
| `K1_tile_036` | 0 → 0 / 31 | 21 → 21 |
| `K1_tile_050` | 0 → 30 / 30 | 30 → 0 |
| `K2_tile_057` | 0 → 0 / 29 | 29 → 29 |
| `K2_tile_058` | 0 → 0 / 30 | 21 → 21 |
| `VK_hillv_0004` | 0 → 0 / 31 | 31 → 31 |
| `VK_hillv_0010` | 30 → 30 / 30 | 0 → 0 |
| `VK_hillv_0022` | 0 → 0 / 31 | 31 → 31 |

언덕을 지난 뒤 처음 차이가 난 세 건(`tile_031` 두 건, `tile_050`)에서는 후보 빌드 판단기에 네 가지 지도 재생을 각각 공급했다. 실패 직전 30프레임에서 정상 확장 제거, 평대 마스크 교체, 둘을 함께 적용한 경우까지 **출력 경로가 기록 그대로 재생한 경우와 완전히 같았다**. `K1_tile_031`과 `K2_tile_031`의 옛 판단 코드가 낸 유효 경로 길이 중앙값은 0.380 m와 0.261 m였다. `K1_tile_050`은 지도 자체에 곡선 단절이 있었고, 옛 코드가 내놓은 경로도 30/30프레임에서 정답에서 벗어났다.

**판정.** 세 건(`K2_tile_058`, `VK_hillv_0004`, `VK_hillv_0022`)에서는 두 옵션의 지도 기여가 없었다. `K1_tile_017`과 `tile_031` 두 건에서는 동일 입력 판단 재생에서 후보 빌드가 짧은 경로만 내놓는 현상이 확인됐다. `K1_tile_050`은 후속 곡선의 지도 단절과 양쪽 판단기의 서로 다른 실패가 겹쳤다. 그 밖의 세 건은 실패 직전 관측에서 한쪽 언덕 옵션으로 귀속할 증거가 없었다. 설정 효과를 확정하려면 같은 빌드에서 V9·정상 확장만·평대 사전값만을 비교해야 한다. 이번에는 인지 런타임 수정안을 채택할 근거가 없었다.

### 실행 명령

이 절의 `hill_phase_eval` / `hillpack_*` 도구는 2026-12-05 언덕 삭제로 제거됨

```bash
p=/home/rvlab/miniforge3/envs/lf_b_dl/bin/python
b=/home/rvlab/26_robotprogramming_project/experiments/results/lead
w=experiments/results/lead/perception_work/round5
export PYTHONPATH=src/line_follower OPENBLAS_NUM_THREADS=1
"$p" experiments/eval/hillpack_failure_eval.py --lead "$b" --jobs 3 \
  --out "$w/pairs_final.json" K1_tile_017 K1_tile_031 K2_tile_031 K1_tile_036 \
  K1_tile_050 K2_tile_057 K2_tile_058 VK_hillv_0004 VK_hillv_0010 VK_hillv_0022
"$p" experiments/eval/hillpack_planner_ablation.py --lead "$b" --pairs "$w/pairs_final.json" \
  --jobs 3 --out "$w/planner_builds.json"
"$p" experiments/eval/hillpack_planner_ablation.py --lead "$b" --pairs "$w/pairs_final.json" \
  --jobs 3 --observation-ablations --cases K1_tile_031 K2_tile_031 K1_tile_050 \
  --out "$w/planner_ablations.json"
"$p" -m pytest -q src/line_follower/test experiments/eval/test_hill_phase_eval.py \
  experiments/eval/test_deck_far_eval.py experiments/eval/test_hill_zone_eval.py experiments/worlds/test_gen_tiles.py
```

단위·평가 테스트 170개가 통과했다. Isaac과 Gazebo 폐루프를 새로 실행하지 않았다.
