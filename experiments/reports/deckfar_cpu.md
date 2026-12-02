# 평대 원거리 선 후보 CPU 재생

## 평가 설정

- 기준선은 작업 시작 시점 `2fc8392`의 V10 런타임 기본 지도다. `map_hill_elev=true`, `map_near_priority=true`, `map_near_margin=0`, `map_far_confirm=3`, `map_planning_layer=raw`를 사용했다.
- 후보 1은 `map_deck_far_confirm=1`이다. 평대에서 신뢰도 180 미만인 선 검출은 한 번에 지도에 넣을 수 있다. 같은 범위에서 검출이 누락되면 기존 선과 근거리 우선순위 값을 보존한다. 근거리 관측과 경사로 측면 정리는 기존 규칙을 따른다.
- 후보 2는 `deck_far_crossline=true`다. 평대에서 전방 1.0 m 이상인 BEV 행의 유효한 두 선 픽셀 사이가 3칸(1.5 cm) 이하면 채운다. 로그에 남은 이진 마스크로 런타임과 같은 처리를 재생할 수 있다. 양쪽 끝을 포함해 통째로 빠진 선은 이 방식으로 복원할 수 없다.
- 기준선, 후보 1, 후보 2, 결합을 `crest_tiles` 30개와 `coverage_val/wide/runs` 10개의 같은 로그로 재생했다. 지도 정밀도와 재현율은 기존 V10 하네스와 같은 2 cm 허용 오차를 적용했다. 경사로 재현율은 경사로 영역의 15 cm 이내 선을 대상으로 했다. 단절률은 15프레임마다 전방 5–60 cm에 9 cm 초과 연속 미검출이 있는지 확인해 계산했다.
- 비교군별 분자와 분모를 주행 간 합산했다. 로그에 유효한 `far` 또는 `add_only` 마스크가 있으면 기록된 그대로 지도 갱신에 전달했다.
- 평대 구역의 분모는 기준선 재생에서 **처음 유효하게 관측된 프레임이 평대**인 정답 중심선 칸이다. 유효 마스크로 구역을 정하고 최종 지도에서 2 cm 이내 선을 찾았다. 네 비교군에 같은 구역을 적용했다.

## 결과

괄호는 V10 기본 대비 차이다. 비율 차이는 퍼센트포인트(pp), 거짓 칸 차이는 개수와 상대 증가율로 표기했다.

### crest_tiles · 30개 주행, 46,002 프레임 중 평대 833

| 비교군 | 정밀도 | 거짓 칸 | 전체 재현율 | 경사로 재현율 | 평대 구역 재현율 | 9 cm 초과 단절률 |
|---|---:|---:|---:|---:|---:|---:|
| V10 기본 | 97.9407% | 6,342 | 93.4070% | 87.4500% | 98.4092% | 8.8678% |
| 후보 1 | 97.7927% (−0.1480 pp) | 6,837 (+495, +7.81%) | 93.4124% (+0.0054 pp) | 87.4500% (0.0000 pp) | 98.4976% (+0.0884 pp) | 8.3770% (−0.4908 pp) |
| 후보 2 | 97.9410% (+0.0003 pp) | 6,342 (0, 0.00%) | 93.4070% (0.0000 pp) | 87.4500% (0.0000 pp) | 98.4092% (0.0000 pp) | 8.8678% (0.0000 pp) |
| 결합 | 97.7858% (−0.1549 pp) | 6,860 (+518, +8.17%) | 93.4151% (+0.0081 pp) | 87.4500% (0.0000 pp) | 98.5418% (+0.1326 pp) | 8.3770% (−0.4908 pp) |

### coverage_val · 10개 주행, 18,227 프레임 중 평대 503

| 비교군 | 정밀도 | 거짓 칸 | 전체 재현율 | 경사로 재현율 | 평대 구역 재현율 | 9 cm 초과 단절률 |
|---|---:|---:|---:|---:|---:|---:|
| V10 기본 | 98.6785% | 1,535 | 98.4260% | 99.9283% | 94.3511% | 5.5973% |
| 후보 1 | 97.5672% (−1.1113 pp) | 2,862 (+1327, +86.45%) | 98.6378% (+0.2118 pp) | 99.9283% (0.0000 pp) | 97.3028% (+2.9517 pp) | 5.5973% (0.0000 pp) |
| 후보 2 | 98.6785% (0.0000 pp) | 1,535 (0, 0.00%) | 98.4260% (0.0000 pp) | 99.9283% (0.0000 pp) | 94.3511% (0.0000 pp) | 5.5973% (0.0000 pp) |
| 결합 | 97.5631% (−1.1154 pp) | 2,867 (+1332, +86.78%) | 98.6378% (+0.2118 pp) | 99.9283% (0.0000 pp) | 97.3028% (+2.9517 pp) | 5.5973% (0.0000 pp) |

### CPU 게이트

| 비교군 | `crest_tiles` 평대 구역 정답 칸 | `crest_tiles` 최종 거짓 칸 증가 | `coverage_val` 전체 재현 정답 칸 | 판정 |
|---|---:|---:|---:|---|
| 후보 1 | 4,454 → 4,458 / 4,526 | 6,342 → 6,837 (+7.81%) | 26,951 → 27,009 / 27,382 | 통과 |
| 후보 2 | 4,454 → 4,454 / 4,526 | 6,342 → 6,342 (0.00%) | 26,951 → 26,951 / 27,382 | 실패 · 평대 구역 개선 0칸 |
| 결합 | 4,454 → 4,460 / 4,526 | 6,342 → 6,860 (+8.17%) | 26,951 → 27,009 / 27,382 | 통과 |

후보 1과 결합은 게이트를 통과했고, `coverage_val`의 최종 거짓 칸은 각각 86.45%, 86.78% 증가했다. 후보 2는 프레임별 BEV에 `crest_tiles` 2,590칸, `coverage_val` 2,877칸을 추가했지만, 단독 적용에서는 두 세트 모두 최종 재현율이 같았다. 결합의 `crest_tiles` 평대 구역 증가는 후보 1 단독보다 2칸 많았다.

## 후보 3 · 평대 기록 후 삭제

원시 지도의 빈 칸이 선으로 바뀐 프레임이 평대인 경우를 추적했다. 이후 검출이 이어진 칸도 최초 등록 상태로 추적하고, 한 번 지워진 다음에는 다시 등록한 프레임부터 추적했다. 최종 지도에서 복구됐더라도 삭제가 관측되면 포함했다. 삭제 상태별로 한 주행의 동일 칸을 한 번만 셌으며, 전체 삭제는 상태 간 중복을 제거했다. 정답 선과 2 cm 이내면 참, 그 밖이면 거짓으로 분류했다.

각 칸은 `참 / 거짓` 수를 나타낸다. 상태 미상 프레임의 삭제는 0건이었다.

| 로그 세트 | 비교군 | 평대 등록 | 평대 삭제 | 내리막 삭제 | 평지 삭제 | 오르막 삭제 | 전체 삭제 |
|---|---|---:|---:|---:|---:|---:|---:|
| crest_tiles | V10 기본 | 29,295 / 1,362 | 11,125 / 760 | 2,587 / 90 | 1,081 / 238 | 197 / 0 | 12,527 / 1,063 |
| crest_tiles | 후보 1 | 31,605 / 9,010 | 6,676 / 178 | 3,900 / 1,262 | 3,255 / 6,795 | 197 / 0 | 11,986 / 8,216 |
| crest_tiles | 후보 2 | 29,420 / 1,396 | 11,154 / 794 | 2,591 / 90 | 1,089 / 238 | 197 / 0 | 12,582 / 1,097 |
| crest_tiles | 결합 | 31,753 / 9,110 | 6,676 / 178 | 3,937 / 1,281 | 3,297 / 6,853 | 197 / 0 | 12,065 / 8,293 |
| coverage_val | V10 기본 | 10,306 / 7,991 | 163 / 4,080 | 2,545 / 567 | 331 / 3,465 | 0 / 0 | 3,035 / 7,877 |
| coverage_val | 후보 1 | 10,341 / 11,601 | 163 / 187 | 2,545 / 1,632 | 331 / 8,345 | 0 / 0 | 3,036 / 10,160 |
| coverage_val | 후보 2 | 10,306 / 8,047 | 163 / 4,132 | 2,545 / 567 | 331 / 3,472 | 0 / 0 | 3,035 / 7,933 |
| coverage_val | 결합 | 10,341 / 11,702 | 163 / 187 | 2,545 / 1,643 | 331 / 8,430 | 0 / 0 | 3,036 / 10,256 |

`crest_tiles` 기준선에서는 평대가 삭제된 참 칸이 가장 많은 상태였다(11,125칸). 후보 1 적용 후 평대에서 삭제된 참 칸은 6,676칸으로 줄었고, 평지에서 나중에 삭제된 거짓 칸은 238칸에서 6,795칸으로 늘었다. 삭제 집계는 최종 지도에 남는 거짓 칸과 별도로 주행 도중 나타났다가 사라진 칸을 포함한다.

## 재현 명령

작업 트리 루트에서 실행했다. 이전 로그가 가리키는 맵 JSON은 저장소 생성기와 같은 시드로 이 작업 트리 안에서 다시 만들었다. 로그 입력은 원본 결과 디렉터리에서 읽었다.

```bash
PIP_CONFIG_FILE=/dev/null nice -n 19 python3 -m pip install \
  --target experiments/results/lead/deckfar_cpu/deps313 \
  'opencv-python-headless==4.11.0.86' 'scipy==1.17.1' --no-deps

nice -n 19 python3 experiments/worlds/gen_tiles.py \
  --out experiments/results/lead/deckfar_cpu/maps/tiles60
nice -n 19 python3 experiments/worlds/gen_tiles.py --n 160 --start 750 --seed 1750 \
  --decoys 3 --prefix decoy --out experiments/results/lead/deckfar_cpu/maps/decoy1000/part3

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  PYTHONPATH=src/line_follower:experiments/results/lead/deckfar_cpu/deps313 \
  nice -n 19 python3 experiments/eval/deckfar_cpu_eval.py \
  --logs-root /home/rvlab/26_robotprogramming_project/experiments/results/lead \
  --maps-root experiments/results/lead/deckfar_cpu/maps \
  --out experiments/results/lead/deckfar_cpu/summary.json --jobs 4 --baseline-ref 2fc8392
```

평대 프레임이 포함된 로그도 별도로 검증했다.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  PYTHONPATH=src/line_follower:experiments/eval:experiments/results/lead/deckfar_cpu/deps313 \
  nice -n 19 python3 -c 'from pathlib import Path; from deckfar_cpu_eval import run_one; r = run_one((Path("/home/rvlab/26_robotprogramming_project/experiments/results/lead/crest_tiles/C_tile_009"), Path("experiments/results/lead/deckfar_cpu/maps"), "2fc8392")); print(r["run"], r["frames"], r["deck_frames"], r["baseline_grid_sha256"])'

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  PYTHONPATH=src/line_follower:experiments/results/lead/deckfar_cpu/deps313 \
  nice -n 19 python3 -m pytest -q src/line_follower/test
```

수정 전 `2fc8392`와 수정 후 옵션을 끈 상태의 최종 원시 지도 2,400×2,400 전체를 비교했다. 두 로그 모두 배열이 일치했다.

| 로그 | 사용 프레임 | 평대 프레임 | 최종 배열 SHA-256 |
|---|---:|---:|---|
| `C_tile_002` | 1,707 | 0 | `47e64e0ef140dd46819593a789dfe25c82d432455b961842917315490f0cb947` |
| `C_tile_009` | 1,844 | 39 | `10f9231ce6f4be99884d7b5387b9e565fa340368b7e470c06ef2dbfe8f2dd401` |

전체 단위 테스트는 162개 통과했다(28.43초).

새 Isaac·Gazebo 주행, Jetson 실물, 전체 CI 5단계는 안 돌림. 고정된 관측 로그의 결과라 주행 경로나 완주율 변화는 이 평가의 범위 밖이다.
