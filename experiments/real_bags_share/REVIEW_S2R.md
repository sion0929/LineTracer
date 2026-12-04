# S2R 검토 — 2026-12-04 실물 bag 공유본 (영상·큰 배열 제외, 14개)

결론: **고칠 것 있음(막음 0)** — bag 14개는 그대로 올려도 된다. 개인 정보·경로는 실제 0건이고, README/RESULT/PR 본문의 사실 오류 몇 곳(토픽 주기, v4 점프 시각, 17회 끊김)만 고쳤다. bag 파일 자체는 손대지 않았다.

- 검토 기준: `PROMPT_S2.txt`(먼저 읽음), 브랜치 `t/real-bags-share-20261204`, HEAD `4d427c53`.
- 원본 `experiments/real_bags_share/in/bags_ext/`는 읽기만 했다. 이 PC에는 `ros2`가 없다.

## 1. 항목별 판정

| # | 항목 | 판정 | 근거 |
|---:|---|---|---|
| 1 | 개인 정보·로컬 경로 | **문제 없음** | data/ 전체를 바이트·MCAP 압축 해제까지 훑어 실제 경로/사용자/호스트/메일/IP/MAC/AI 이름 0건. 아래 3절 |
| 2 | 다시 쓴 bag 무결성 | **문제 없음** | 14/14 rosbags 열림, mcap summary 읽힘, 남긴 토픽 수·첫/끝 시각·payload sha256 모두 원본과 같음. 제외 토픽은 4개뿐(작은 토픽 누락 0). `recording_status`만 `bag_path` 고침, 나머지 필드 동일. metadata.yaml 주제·개수·시작·길이 일치. 아래 2절 |
| 3 | 14개 목록·크기 | **문제 없음** | 지시 목록과 정확히 일치(빠짐·추가 0). MCAP 합계 11,532,956 B, 최대 2,290,283 B. 둘 다 50 MB/300 MB 이하 |
| 4 | README 사실 확인 | **고칠 것(고치면 좋음, 비막음)** | (a)(b) 핵심 수치는 대부분 맞음. 토픽 표 주기 5줄, v4_221725 최대 계단 시각, 17회 끊김 서술을 고침. 아래 4절 |
| 5 | 그림 | **문제 없음** | 93,661 B(≤512 KB), 1198×694 RGBA, PNG 청크는 IHDR/IDAT/IEND만(메타데이터 없음), 스크립트 재생성과 바이트 동일. 다만 이 모델은 이미지 입력을 지원하지 않아 **육안 표시는 못 했다** |
| 6 | PR 본문 초안 | **고칠 것(고치면 좋음, 비막음)** | 사실·크기·로컬 경로 없음은 맞음. 빠진 15개 중 `2_sensor_measure` 이유 한 줄을 보강. 아래 6절 |

## 2. 내가 다시 계산한 검증 표 (verify_share.py 미사용)

`experiments/real_bags_share/tmp_s2r/independent_verify.py` — rosbags `Reader`와 `mcap.reader`로 원본·출력 양쪽을 직접 읽어 계산했다.

- rosbags 열림 14/14, mcap summary 읽힘 14/14(모두 schemas ≥ 4), metadata.yaml 주제·개수·시작·길이 14/14 일치.
- 제외 토픽: `0_old_code` 4개는 4개(`/camera/image_raw`, `/lf/perception/frame`, `/lf/map`, `/lf/map/patch`) 모두 제외, 나머지 10개는 3개 제외(원본에 `/lf/map/patch` 없음). **작은 토픽 누락 0, 추가 토픽 0.**
- `/gcs/recording_status` `bag_path` 고침: 876 + 163 + 219 + 224 = **1,482개**. 모두 `bag_path`가 bag 이름과 같고, `bag_path`를 빈 문자열로 만든 뒤 다시 직렬화하면 원본과 바이트가 같다(나머지 필드 동일).

| 분류 | bag | 열림 | 남긴 토픽 | mcap summary | 메시지 수 | 첫/끝 시각 | sha256 | metadata | 길이 s | KB |
|---|---|:--:|:--:|:--:|:--:|:--:|:--:|:--:|---:|---:|
| 0_old_code | `20261204T091104_b9fddc88` | 예 | 9 | 4453 | 4453 | 같음 | 같음 / `recording_status` 고침 876 | 일치 | 175.0 | 232 |
| 0_old_code | `20261204T091531_61cbb0d3` | 예 | 9 | 2482 | 2482 | 같음 | 같음 / 고침 163 | 일치 | 33.5 | 312 |
| 0_old_code | `20261204T102336_f3d4fa4d` | 예 | 9 | 5055 | 5055 | 같음 | 같음 / 고침 219 | 일치 | 44.3 | 419 |
| 0_old_code | `20261204T102634_50bb7129` | 예 | 8 | 3235 | 3235 | 같음 | 같음 / 고침 224 | 일치 | 45.3 | 211 |
| 4_v4_autonomous | `v4_20261204T221725` | 예 | 7 | 38195 | 38195 | 같음 | 같음 | 일치 | 264.1 | 2290 |
| 4_v4_autonomous | `fwd_v4_20261204T222546` | 예 | 7 | 35045 | 35045 | 같음 | 같음 | 일치 | 318.4 | 1837 |
| 4_v4_autonomous | `rev_v4_20261204T224028` | 예 | 7 | 28359 | 28359 | 같음 | 같음 | 일치 | 239.6 | 1712 |
| 4_v4_autonomous | `fwd_v4_20261204T230704` | 예 | 8 | 13615 | 13615 | 같음 | 같음 | 일치 | 65.2 | 860 |
| 5_v4_failed | `fwd_v4_20261204T225745` | 예 | 5 | 3146 | 3146 | 같음 | 같음 | 일치 | 38.6 | 181 |
| 5_v4_failed | `fwd_v4_20261204T225914` | 예 | 7 | 34435 | 34435 | 같음 | 같음 | 일치 | 242.7 | 1731 |
| 5_v4_failed | `fwd_v4_20261204T230356` | 예 | 7 | 14954 | 14954 | 같음 | 같음 | 일치 | 119.8 | 705 |
| 5_v4_failed | `rev_v4_20261204T225510` | 예 | 5 | 8260 | 8260 | 같음 | 같음 | 일치 | 104.3 | 453 |
| 3_spin_test | `spin_ccw_20261204T213552` | 예 | 4 | 8043 | 8043 | 같음 | 같음 | 일치 | 103.2 | 460 |
| 3_spin_test | `spin_cw_20261204T213808` | 예 | 4 | 2033 | 2033 | 같음 | 같음 | 일치 | 25.4 | 130 |

- 청크 압축: 68개 청크 전부 `zstd`. (README의 "MCAP 청크는 zstd" 맞음)
- 091104·091531의 mcap 요약에서 `/gcs/command_events`(메시지 0개)가 채널별 통계에서 빠지는데, 이는 0개 채널을 통계에서 빼는 mcap 동작이며 채널·metadata에는 남아 있다. 오류 아님.
- `ros2 bag info`/`play`는 이 PC에 `ros2`가 없어 **현장 확인 필요**(도커 새로 띄우지 않음).

## 3. 개인 정보·경로 스캔 (종류별 건수)

방법: data/ 전체를 (i) 텍스트 파일 바이트, (ii) MCAP 헤더·스키마·채널 메타데이터·메타데이터 레코드, (iii) MCAP 메시지 payload의 printable 문자열까지 직접 훑었다. 원본 `run_metadata.json`·로그에서 찾은 사용자 토큰(1글자)은 오탐이 커서 **경로 접두로만** 검색했고, 값은 이 문서에 쓰지 않는다.

| 패턴 | data/ 결과 | 비고 |
|---|---:|---|
| 홈 디렉터리 경로 | 0 | |
| 루트·틸드 홈 경로 | 0 | 원시 틸드 일치는 93건 잡히나 전부 float 바이트 우연 |
| 컨테이너·외장 절대 경로(ws·media·opt·srv) | 0 | |
| 원본에서 찾은 Jetson 사용자 경로 접두 | 0 | |
| 이 PC 사용자명 | 0 | |
| 원본에서 찾은 호스트 이름 | 0 | |
| 이메일 | 0 | |
| IPv4 | 0 | |
| MAC | 0 | |
| AI 도구 이름 | 0 | |
| 사람 이름 패턴(한글 성+이름, 알려진 핸들) | 0 | |

- 틸드 홈 원시 정규식은 printable 4–7글자 조각 17건이 잡혔다(예: 바이너리 float 사이의 짧은 조각). 경로 문자(`/` 뒤)가 이어지는 **실제 경로 모양은 0건**이다.
- 문서 3개(`data/real_bags_20261204/README.md`, `RESULT_S2.md`, `PR_BODY_draft.md`)만 따로 훑어도 위 패턴 전부 0건. **개인 정보·경로 때문에 고친 곳은 없다.**
- 스크립트에는 탐지/치환용 패턴으로만 문자열이 있다(`privacy_scan.py`의 AI 도구 이름 6건, `rewrite_share.py`의 컨테이너 작업 경로·틸드 홈 치환 정규식). 실제 경로·사용자 값은 없다.
- 커밋 메시지 `git log -4 --format=%B`: S2 커밋 2개에 AI 도구 공동작성 트레일러(지시대로 넣은 것) 2건. 그 아래 기준 머지 커밋에는 GitHub 핸들 1건이 있으나 S2 작업 전 main 이력이라 범위 밖. 홈 경로·메일·IP는 없다.
- 남은 관찰(막음 아님): sidecar `run_metadata.json`에 `environment.platform`(커널/tegra 문자열)과 `run_id`가 남아 있다. 사용자·호스트·경로는 아니지만 엄격히 지우려면 선택 사항.

## 4. README 사실 대조 (표본 5개 + 원점 사례)

bag을 직접 열어 계산한 값과 README를 대조했다.

| bag | README 주장 | 내 계산 | 판정 |
|---|---|---|---|
| `fwd_v4_20261204T222546` | 길이 318.4 s, 정방향, 최고 0.12 m/s | 318.4 s, `/cmd_vel` 선속도 양수만(최대 0.12), 위치 +2.15 m(정방향), 7토픽 | 맞음 |
| `rev_v4_20261204T224028` | 길이 239.6 s, 역방향, OpenCR 173.3–237.6 s | 239.6 s, `/cmd_vel` 선속도 양수(역방향은 트랙 진행 방향 표기), 명령 0인데 `/odom` −0.160–0.184 m/s, 구간 173.3–237.6 s | 맞음 |
| `v4_20261204T221725` | 길이 264.1 s, 146 s 동안 12.1 m, "198 s 0.9 m 점프 없음", 최대 계단 0.061 m(196.2 s), pose 0.102 m(59.2 s), 87.2 s 1.87 m/s, 끊김 17회 | 264.1 s, BAGS_INDEX의 START/KILL(+31~+177 s) 구간 12.08 m, 0.9 m 점프 없음, 최대 계단 0.061 m(**95.9 s**, 0.5 s 끊김 구간), 정상 구간 최대 0.040 m(87.2 s), pose 0.102 m(59.2 s), 1.875 m/s(87.24 s), ≥0.5 s 끊김 `/odom`·`/imu` 11회 | **시각·끊김 횟수 고침** |
| `fwd_v4_20261204T230704` | 길이 65.2 s, `/odom` (12.69, 7.27), `/lf/odom0` (−0.25, −0.06) | 65.2 s, `/odom` (12.69, 7.27), `/lf/odom0` (−0.25, −0.06) | 맞음 |
| `spin_ccw_20261204T213552` | 길이 103.2 s, +1081.95 deg, 평균 24 deg/s, `/cmd_vel` 없음 | 103.2 s, yaw +1081.98 deg, 회전 구간 평균 23.5 deg/s, `/cmd_vel` 없음 | 맞음 |
| `20261204T091104_b9fddc88` | 첫 `/odom` (−3477.51, 7822.17), 10.25 s에 (−11234.81, 7987.50) 7,759 m, 68.60 s에 (0,0) 13,785 m | 첫 위치·10.25 s 좌표·7,759.07 m·68.60 s (0,0)·13,784.82 m 모두 일치 | 맞음 |

- "12-04 자율 주행 planner=rule, 최고 0.12 m/s": **V4 4개 모두 `/cmd_vel` 최대 선속도 0.12 m/s**로 맞다. `planner=rule`은 bag 토픽만으로는 확인할 수 없고(지시·현장 기록 근거), 이 문서에 그렇게 적혀 있지 않아 문제로 잡지 않았다.
- 토픽 표에 적힌 12개 실제 토픽의 타입은 bag과 모두 일치. `/joy`는 14개에 없음(맞음).
- 토픽 표 **주기**는 5줄이 틀려 고쳤다: `/cmd_vel` 17–25→약 50 Hz(20–50), `/lf/cmd_vel_gated` 23–25→약 50 Hz, `/lf/path` 2–14→약 30 Hz, `/battery_state` 약 1→약 20 Hz, `/imu`·`/odom`·`/lf/pose` 18–20→약 20 Hz.
- README의 "여는 법" rosbags 3줄 예시는 그대로 실행해 정상 동작(토픽·시각·길이 출력). `ros2 bag info/play`는 위와 같이 현장 확인 필요.

## 5. 그림 `fig_cmd_vs_odom.png`

- 93,661 bytes(≤512 KB), 1198×694, RGBA. PNG 청크 `IHDR`/`IDAT`×2/`IEND`만 있고 `tEXt`/`iTXt`/`zTXt`/`eXIf` 없음 → 메타데이터·경로 없음.
- `plot_cmd_vs_odom.py` 기본값(`fwd_v4_20261204T222546`)으로 `tmp_s2r/`에 다시 그려 비교: 크기·픽셀 **완전 동일**(차이 0). 축: 위 `linear speed [m/s]`, 아래 `angular speed [rad/s]`, x `bag time [s]`, 범례 `cmd linear`/`odom linear`, `cmd angular`/`odom angular`. 제목은 bag 이름만.
- 이 모델은 이미지 입력을 지원하지 않아 눈으로 보는 확인은 못 했다(도구가 이미지를 표시하지 못함). 위 코드·재생성·비흰 픽셀(88,677개)로 내용을 확인했다.

## 6. PR 본문 초안

- 로컬 경로·사용자·호스트·메일·IP 없음(위 3절). 크기(11.533 MB/2.290 MB), 원본 29개 119.53 GB, 제외 4토픽, 빠진 15개 목록 모두 맞다.
- 보강: 빠진 15개 중 `2_sensor_measure` 4개의 이유(측정 세션이라 제어 주행 기록이 아님)를 한 줄 추가했다.
- v4_221725 "최대 계단 0.061 m"에 시각 (95.9 s)을 붙였다(값은 맞고 시각만 정확히).

## 7. 내가 고친 곳 (문서만, bag 파일 아님)

| 파일 | 고친 내용 |
|---|---|
| `data/real_bags_20261204/README.md` | 토픽 표 주기 5줄(`/imu`,`/odom`,`/cmd_vel`,`/lf/cmd_vel_gated`,`/lf/pose`,`/lf/path`,`/battery_state`), v4_221725 최대 계단 시각 196.2→95.9 s와 정상 구간 0.040 m 추가, 17회 끊김을 "BAGS_INDEX 17회, 공유본에서는 11회(17회 확인 못 함)"로 수정 |
| `experiments/real_bags_share/RESULT_S2.md` | 같은 v4_221725 시각·정상 구간 값 수정 |
| `experiments/real_bags_share/PR_BODY_draft.md` | v4_221725 시각 (95.9 s) 추가, `2_sensor_measure` 제외 이유 추가 |

개인 정보·경로가 남아서 고친 문서는 없다(이미 0건).

## 8. 실행한 명령 / 한계

```bash
nice -n 19 python experiments/real_bags_share/tmp_s2r/topics_inventory.py
nice -n 19 python experiments/real_bags_share/tmp_s2r/independent_verify.py
nice -n 19 python experiments/real_bags_share/tmp_s2r/privacy_scan_s2r.py data
nice -n 19 python experiments/real_bags_share/tmp_s2r/readme_facts.py
nice -n 19 python experiments/real_bags_share/tmp_s2r/details.py
python experiments/real_bags_share/plot_cmd_vs_odom.py --out experiments/real_bags_share/tmp_s2r/fig_regen.png
```

- 검증·스캔은 각 1회 실행 값이다. 검증은 결정적이지만 반복 측정은 하지 않았다.
- 개인 정보 스캔은 패턴 기반이라, 패턴에 걸리지 않는 정보가 없다는 증명은 아니다.
- `ros2 bag info/play`는 이 PC에 ros2가 없어 현장 확인이 필요하다.
- 그림은 육안 확인을 못 했고(이미지 입력 미지원), 스크립트·재생성·청크 검사로 대체했다.
