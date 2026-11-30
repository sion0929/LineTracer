# 판단 → 제어·인지 팀 전달 사항 (2026-11-30)

판단 노드 `judge`를 Gazebo(V9 `rule.yaml`, decoy 학습 맵)에서 더미와 짝지어 돌리며 실패 장면을 인지 로그로 다시 그려 본 결과다(`experiments/planning/fail_sheet.py`, `t_debug.py`). 판단만으로는 고칠 수 없는 실패를 정리했다.

## 1. 제어 팀: 짧은 S자 꺾임의 두 번째 코너에서 지나침

- **상황:** 22 cm 간격 직각 코너 두 개(S자, tile 맵에 흔함). 두 번째 코너에서 로봇이 꺾지 못하고 바깥으로 3 cm → 6 cm 넘게 지나쳐 0.12 m 이탈.
- **판단 경로는 맞다:** 지나치기 직전 프레임에서 경로(`/lf/path`)는 코너를 정확히 꺾고 있다. 판단 6가지 변형(더미 포함)이 같은 로그에서 똑같은 경로를 낸다.
- **예:** `out/plan_g20h/07_02`(decoy_0026, 1.5 m), decoy_0026은 더미·judge 4/4회 같은 자리에서 실패.
- **재현:** `python3 experiments/planning/t_debug.py out/plan_g20h/07_02 --planner judge --params src/line_follower/config/rule.yaml --frame 150 --out t.png` (165, 180 프레임과 비교)
- **제안:** 코너 직전 감속 또는 급회전 처리. 판단이 점마다 목표 속도를 줄 수 있다(코너까지 거리·꺾임 각을 판단이 알고 있음) — `LinePath` 계약 변경이 필요해 먼저 합의하고 싶다.

## 2. 인지 팀: Gazebo 오도메트리 미끄러짐으로 지도 왜곡

- 같은 선이 3–6 cm 어긋나 두 번 그려지거나, 직선이 지도에서 휘거나 비스듬히 그려진다(방향 추정이 틀어짐). bench `slip_count`가 큰 주행에서 많다.
- 판단은 이에 맞춰 두 가지를 견디게 했다: 두 번 그려진 코너를 결승 T로 보지 않기, 교차로 직진 팔이 옆으로 4 cm 어긋나도 인정.
- **예:** decoy_0033(3.0 m), decoy_0035(2–3 m)는 이탈 직전 지도의 직선이 휘어 있다.
- `docs/PERCEPTION_HANDOFF.md`의 Isaac 수치(오도메트리 = 정답)와 달리 Gazebo는 미끄러짐이 있어 실물에 더 가깝다. 실물에서도 생길 수 있다.

## 3. 인지 팀: V3 로그 0062 — 진짜 선이 지도에서 지워짐

- `experiments/planning_logs/V3-NearRule640Hill/0062_decoy_0061`, 정답 경로 11.4–12.5 m. 선이 있어야 할 칸이 '봤는데 비었음'(seen, line 없음)으로 남아 판단이 길을 찾을 수 없다. 같은 맵의 V0 로그는 정상.
- `python3 experiments/planning/t_debug.py experiments/planning_logs/V3-NearRule640Hill/0062_decoy_0061 --planner judge --s 11.6 --out t.png`

## 4. 참고: Gazebo 기준선

- 맵당 동시 5개, decoy 학습 맵 0000–0039. 더미 완주율 15–20 %, judge 25–38 %. 실패의 대부분은 1·2번 원인으로 더미와 judge가 같은 자리에서 실패한다.
- 공식 트랙은 아직 돌리지 않았다(R8: 마지막 확인용).
