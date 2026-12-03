# plan_cases — 판단 팀용 시험 맵 (358개, 15 그룹)

한 맵에 한 상황만 넣은 짧은 트랙이다(시작 T → 진입 직선 0.9 m → 상황 → 진출 직선 → 끝 T). 길이는 3.1–9.9 m. 맵마다 **판단 채점용 메타데이터**(`"plan"`)가 JSON에 들어 있어서 결정 지점을 자동으로 찾아 채점할 수 있다. 선 폭 2 cm, 카메라 가시 거리 0.31–1.3 m는 공식 규격과 같다. 장애물은 없다.

- 생성기: `experiments/worlds/gen_plan_cases.py` (`gen_cases.py`의 거북이 프로그램/교차 계산/경사로를 그대로 쓴다. `gen_cases.write_track`에 끝 T 막대 길이 인자 `finish_bar`만 추가했고 기본값은 그대로다)
- 시험: `experiments/worlds/test_plan_cases.py`
- 맵은 결정적으로 다시 만들 수 있다(난수 없음, 두 번 생성해 파일 해시 동일 확인). 그래서 `maps/`는 `.gitignore`에 넣었다(19 MB).

## 다시 만드는 법

```bash
~/miniforge3/envs/lf_b_dl/bin/python experiments/worlds/gen_plan_cases.py          # 전체 + 그룹별 미리보기
~/miniforge3/envs/lf_b_dl/bin/python experiments/worlds/gen_plan_cases.py --groups dead_end_cross,loop_recross --no-preview   # 일부 (id는 선택한 그룹만 0부터 다시 매겨지므로 전체 세트는 인자 없이)
~/miniforge3/envs/lf_b_dl/bin/python -m pytest -q experiments/worlds/test_plan_cases.py
```

## 번호, 분할, 시드

- 맵 번호는 0부터: `plan_0000`, `plan_0001`, … (파일 `maps/plan_NNNN.{sdf,stl,json}`). 그룹 순서는 아래 표 순서, 한 변형 다음에 거울(`_m`)이 바로 이어진다.
- `index.csv`: `id, group, map, variant, mirror, length_m, n_decisions, seed, split, params`.
- 분할: `id % 5 == 4` 이면 `val`, 아니면 `train` (train 287 / val 71). 목록은 `list_train.txt`, `list_val.txt`, `list_<그룹>.txt`, `list.txt`.
- 시드: 이 생성기는 난수를 쓰지 않는다. JSON의 `seed` 필드는 **20000 + id** (docs/MAPS.md의 기존 범위 0–39, 1000–, 3000–, 5000–, 7000–, 9000–와 겹치지 않음). 맵 세트 표(docs/MAPS.md 2장)에 한 줄 추가가 필요하다.
- 튜닝에는 train, 최종 확인에는 val을 쓴다(R8의 취지).

## 그룹 (맵 수 = 기본 변형 × 거울)

| 그룹 | 맵 | 내용 / 변형 변수 (`params`) |
|---|---|---|
| loop_recross | 24 | 고리를 돈 뒤 자기 앞 경로를 다시 가로지른다(공식 11/12 구간). 고리 반지름 10/14/18/28 cm, 교차각 60/75/90도, 고리 끝→교차 20–80 cm. 2개는 경사로 뒤 |
| acute_hairpin | 24 | 예각 120–170도 코너(r 0–12 cm), 헤어핀(U턴 r 5/15 cm), 연속 2개(지그재그 150/170도, 이중 U). 2개는 경사로 뒤. r=0이고 130도 이상은 반지름 1.2 cm 호로 만든다(뾰족한 메시 방지) |
| short_finish | 24 | 전체 길이 6.0–9.9 m, 끝 T로 끝난다. 직선/코너/S/U + 경사로 1개 (`total_length_m`) |
| shallow_y | 24 | 갈래각 15/20/25/30도(줄기 기준 ±절반씩), 한 갈래는 막다른 길 20–150 cm. 맞는 쪽은 왼쪽/오른쪽(거울). 경사로 1개 |
| multi_gap | 24 | 끊김 2–4개, 길이 3–15 cm, 간격 10–60 cm. 직선 8, 호 2, 코너 1, 경사로 뒤 1 |
| ramp_corner | 24 | 경사로 갑판·정상·오르막 위의 완만한 굽이(호/지그재그 25–45도), 경사로 발치 직전·직후의 코너(r 0/11 cm) |
| dark_marks | 24 | 검은 얼룩(지름 4–8 cm), 짧은 획(길이 5–15 cm), 선 옆/위/가로지름, 무리, 호·코너 주변, 경사로 뒤. 가짜 길이 아니므로 `decoy_ends`는 비어 있고 `plan.marks`에 위치가 있다 |
| control_plain | 22 | 함정 없는 기준선. 길이 4–9 m, 코너 r 0/11/25 cm, S/U/지그재그, 예각 150도, U턴, 경사로 1개 |
| dead_end_cross | 24 | 교차에서 직진은 막다른 길(5/15/30/60/120/150/200 cm), 진짜 길은 좌/우로 꺾는다. 교차각 60/75/90도, 반대쪽 팔 30 cm 또는 없음(T). 경사로 1개 |
| false_straight | 24 | 코너(r 0/11 cm, 60/90/120도) 뒤로 짧은 직선 꼬리 5–40 cm(코너 꼭짓점 기준). 경사로 1개 |
| t_or_finish | 24 | 진짜 끝 T(막대 10/20/40/60 cm, 비대칭 5+55, 5+30, 경사로 뒤 1), 경로가 꺾이는 중간 T(남는 쪽 10/30/60 cm), 막대가 경로를 가로지르는 가짜 T(대칭 20, 비대칭 5+30) |
| corner_chain | 24 | 코너 다음 반대 코너(S) 또는 같은 쪽 코너(U), 간격 5–40 cm, r 0/11 cm. 경사로 1개 |
| near_parallel | 24 | 경로 옆 10/15/20/25 cm에 평행선 0.5–2 m (직선 8), 호 바깥/안쪽·S굽이 3, 경사로 위 1 |
| double_cross | 24 | 교차 두 개 간격 15–50 cm. `types`: SS(둘 다 직진), ST(둘째에서 꺾음), TS, TT(둘 다 꺾고 직진은 막다른 길 30 cm). 각 60/75/90도. 경사로 뒤 1 |
| cross_after_ramp | 24 | 경사로 발치 뒤 10–60 cm에 교차(막대), 코너(r 0/11), 막다른 교차. 높이 3/5/7 cm |

변형 이름과 변수는 `index.csv`의 `variant`, `params`와 JSON의 `plan.variant`, `plan.params`에 있다. 거울 맵은 이름 끝에 `_m`, 같은 `params`.

경사로는 공식과 같은 오르막 0.44 / 평지 0.44 / 내리막 0.44 m이고 폭은 0.6 m다. 폭이 좁아 갑판 위 방향 전환은 완만한 굽이(옆 이동 ≤ 0.27 m)만 가능하다.

## 메타데이터 (`<맵>.json` → `"plan"`)

```json
"plan": {
  "type": "dead_end_cross", "params": {"stub_cm": 60, "angle": 75, ...}, "variant": "stub060_a75",
  "id": 123, "mirror": false, "split": "train", "seed": 20123, "route_length_m": 3.9,
  "decisions": [
    {"s": 1.600, "kind": "cross", "correct": "left", "decoy_end": [x, y], "notes": "..."},
    {"s": 3.900, "kind": "finish", "correct": "stop", "decoy_end": null, "notes": "finish T"}
  ],
  "gaps": [{"s": 1.20, "length_m": 0.08}],
  "finish_t": {"s": 3.9, "xy": [x, y], "bar_left_m": 0.10, "bar_right_m": 0.10},
  "decoy_ends": [[x, y], ...],
  "ramps": [ ... JSON의 "ramps"와 같은 서술자 ... ],
  "marks": [{"kind": "blob"|"stroke", "xy": [x, y], ...}],        // dark_marks만
  "recross": {"s_first": .., "s_second": .., "xy": [x, y], "angle_deg": ..}   // loop_recross만
}
```

- **s**: JSON의 `centerline`(= `arc_m`) 위 누적 호 길이 [m]. `decisions`는 s 오름차순이고 마지막은 항상 `finish`(s = 경로 길이).
- **kind / s의 위치**: `corner` 회전 시작점(각진 코너는 꼭짓점), `cross` 경로가 교차점에 닿는 곳, `split` 갈래 분기점, `t` 중간 T 꼭짓점, `gap` 끊김 시작, `finish` 끝 T.
- **correct**: `straight`(교차/끊김을 직진으로 통과), `left`/`right`(진행 방향 기준으로 그 쪽 길이 맞음; 코너는 회전 방향), `stop`(끝 T).
- **decoy_end**: 그 결정의 가짜 길(막다른 길) 끝점. 없으면 `null`. 모든 `decoy_end`는 `decoy_ends`에도 들어 있고 칠한 선 위(1 cm 이내)에 있다. 좌표는 JSON의 다른 좌표(`centerline`, `markings`)와 같은 매트 좌표계다.
- **gaps**: `s`는 끊김 시작, `length_m`는 칠하지 않은 구간 길이. `gap` 결정과 1:1이다. 끊김 경계에 정점을 넣어 길이가 정확하다(2 cm 격자 오차 없음).
- 끝 T 막대: `finish_t.bar_left_m/right_m`는 **진행 방향 기준** 왼쪽/오른쪽 길이(비대칭 T는 거울 맵에서 좌우가 바뀐다). 시작 T는 항상 대칭 20 cm.
- 결정이 없는 상황(near_parallel 직선, dark_marks 직선)은 `decisions`에 `finish`만 있다.
- 기존 `case`(그룹, 교차 목록 `crossings`, `feature_s`)도 그대로 들어 있다.

## 알려진 한계

- 획 폭은 선 폭과 같은 2 cm로 고정이다(요청의 1–2 cm 중 상한). 얼룩은 겹친 원형 링으로 채운다.
- 같은 교차 근처의 두 막대가 서로 닿는지는 사진(`previews/preview_<그룹>.png`)으로 확인했다. 자동 검사는 아니다.
- 시험(`test_plan_cases.py`)은 메타데이터 규칙만 검사한다. Gazebo/Isaac 주행은 돌리지 않았다.
