# S2 결과 — 12-04 실물 bag 공유본 (영상·큰 배열 제외, 14개)

- 작업 브랜치: `t/real-bags-share-20261204`
- 원본: `experiments/real_bags_share/in/bags_ext/` (읽기 전용, 수정·삭제·이름 변경 없음)
- 출력: `data/real_bags_20261204/`
- 대상: 제어 담당이 쓸 bag 14개 (0_old_code 4, 4_v4_autonomous 4, 5_v4_failed 4, 3_spin_test 2)
- 제외 토픽: `/camera/image_raw`, `/lf/perception/frame`, `/lf/map`, `/lf/map/patch` (제외 목록 방식)

## 1. 다시 쓴 방법

- `experiments/real_bags_share/rewrite_share.py`
  - 원본 MCAP을 `mcap.stream_reader`로 순차 읽어, 제외 4개 토픽의 채널·메시지만 건너뛰고 나머지를 새 MCAP에 zstd 청크 압축으로 썼다.
  - 메시지는 **직렬화 바이트·log/publish 시각·sequence를 그대로** 복사했다. 스키마 레코드와 채널 메타데이터(`offered_qos_profiles`, `topic_type_hash`)도 원본 그대로 등록했다.
  - `metadata.yaml`은 원본 형식(version 9, storage `mcap`, `topics_with_message_count`, `files`, `ros_distro`)을 따르되, 제외 토픽을 지우고 남긴 토픽의 실제 메시지 수·시작 시각·길이로 다시 계산했다.
  - MCAP Metadata 레코드 2개씩은 오래된 토픽 목록/카운트를 담고 있어 새 파일에 쓰지 않았다. rosbag2가 읽는 데는 필요 없다.
  - 옆 부가 파일은 `data/real_bags_20261204/sidecars/`에 모았다. `run_metadata.json`의 `hostname` 키를 지우고 절대 경로를 상대 경로로 바꿨다. `.recorder.log`의 컨테이너 절대 경로는 bag 이름으로, notes의 홈 경로는 상대 표현으로 바꿨다.

## 2. 검증 표 (출력 그대로)

`nice -n 19 python experiments/real_bags_share/verify_share.py` 1회 실행(미확인).

| 분류 | bag | rosbags 열림 | 남긴 토픽 | 메시지 수 | 첫/끝 시각 | 바이트 sha256 | 출력 MB |
|---|---|---|---|---|---|---|---:|
| 0_old_code | `20261204T091104_b9fddc88` | 예 | 9/9 | 같음 | 같음 | 고침 876개 | 0.232 |
| 0_old_code | `20261204T091531_61cbb0d3` | 예 | 9/9 | 같음 | 같음 | 고침 163개 | 0.312 |
| 0_old_code | `20261204T102336_f3d4fa4d` | 예 | 9/9 | 같음 | 같음 | 고침 219개 | 0.419 |
| 0_old_code | `20261204T102634_50bb7129` | 예 | 8/8 | 같음 | 같음 | 고침 224개 | 0.211 |
| 4_v4_autonomous | `v4_20261204T221725` | 예 | 7/7 | 같음 | 같음 | 같음 | 2.290 |
| 4_v4_autonomous | `fwd_v4_20261204T222546` | 예 | 7/7 | 같음 | 같음 | 같음 | 1.837 |
| 4_v4_autonomous | `rev_v4_20261204T224028` | 예 | 7/7 | 같음 | 같음 | 같음 | 1.712 |
| 4_v4_autonomous | `fwd_v4_20261204T230704` | 예 | 8/8 | 같음 | 같음 | 같음 | 0.860 |
| 5_v4_failed | `fwd_v4_20261204T225745` | 예 | 5/5 | 같음 | 같음 | 같음 | 0.181 |
| 5_v4_failed | `fwd_v4_20261204T225914` | 예 | 7/7 | 같음 | 같음 | 같음 | 1.731 |
| 5_v4_failed | `fwd_v4_20261204T230356` | 예 | 7/7 | 같음 | 같음 | 같음 | 0.705 |
| 5_v4_failed | `rev_v4_20261204T225510` | 예 | 5/5 | 같음 | 같음 | 같음 | 0.453 |
| 3_spin_test | `spin_ccw_20261204T213552` | 예 | 4/4 | 같음 | 같음 | 같음 | 0.460 |
| 3_spin_test | `spin_cw_20261204T213808` | 예 | 4/4 | 같음 | 같음 | 같음 | 0.130 |

| 합계 항목 | 값 |
|---|---:|
| bag 수 | 14 |
| 출력 MCAP 합계 | **11.533 MB** |
| 출력 MCAP 최대 파일 | **2.290 MB** (`v4_20261204T221725`) |
| 메시지 수 일치 | **14/14 bag** |
| 파일 하나 50 MB 이하 | 통과 |
| 합계 300 MB 이하 | 통과 |
| 전체 검증 | 통과 |

- "고침"은 `/gcs/recording_status`의 `bag_path`를 바꾼 토픽이다. 4개 bag 합계 **1,482개** 메시지를 고쳤고, `bag_path` 외 필드는 원본과 같음을 확인했다.
- 나머지 토픽은 토픽별 누적 sha256이 원본과 같다. 첫·마지막 메시지 시각도 토픽마다 같다.
- 옆 부가 파일 합계는 5.429 MB이고, 가장 큰 부가 파일은 1.628 MB다. MCAP과 부가 파일을 모두 합친 `data/real_bags_20261204/`는 17 MB다.

## 3. 다시 직렬화한 토픽과 방법

- 대상: `/gcs/recording_status` (`line_follower_interfaces/msg/RecordingStatus`) — 0_old_code 4개 bag에만 있다.
- 방법: MCAP 안 스키마(msgdef)를 `rosbags` typestore에 등록해 deserialize로 `bag_path`를 확인한 뒤, CDR 문자열 필드만 바이트 단위로 치환했다. 문자열 길이 접두(4바이트)와 4바이트 정렬 패딩을 다시 계산했고, 그 외 바이트는 그대로 두었다.
- 검증: 새 메시지를 다시 deserialize해 `bag_path`가 bag 이름인지 확인하고, 양쪽 `bag_path`를 빈 문자열로 만든 뒤 serialize한 바이트가 같은지 비교했다. 1,482개 모두 통과했다.
- `run_id`는 `lf-YYYYMMDD-HHMMSS` 형식이며 개인 정보가 아니므로 그대로 두었다.

## 4. 개인 정보 점검 (값은 가림)

`nice -n 19 python experiments/real_bags_share/privacy_scan.py --root data/real_bags_20261204 --mcap --discover-from experiments/real_bags_share/in/bags_ext --strict` 1회 실행(미확인).

- MCAP 안 스키마 텍스트, 채널 메타데이터, 헤더, 메시지의 printable ASCII 문자열, 그리고 모든 텍스트 파일(metadata.yaml, sidecar, README)을 훑었다.
- 원본 로그·`run_metadata.json`에서 찾은 사용자 이름·호스트 이름을 검색 패턴에 넣었다. 문서에는 그 값을 쓰지 않았다.

| 패턴 종류 | 결과 |
|---|---:|
| 홈 디렉터리 경로 | 0 |
| 기타 로컬 경로 | 0 |
| `~/` 홈 경로 | 0 |
| 호스트 이름(일반) | 0 |
| 원본에서 찾은 호스트 이름 | 0 |
| 원본에서 찾은 사용자 경로 | 0 |
| 사용자 이름 토큰 | 0 |
| 메일 | 0 |
| IPv4 | 0 |
| MAC | 0 |
| AI 도구 이름 | 0 |
| **합계** | **0건** |

- 스캐너가 실제로 잡는지 확인하려고 같은 패턴으로 원본 텍스트를 훑었더니 홈 경로 21줄, 기타 로컬 경로 8줄, 호스트 이름 5줄, AI 도구 이름 6줄, 사용자 경로 21줄이 나왔다(합계 85줄). 원본 MCAP 1개를 `--mcap`으로 훑었을 때는 기타 로컬 경로 163건, 사용자 경로 2건이 나왔다. 출력 공유본에서는 모두 0건이다.
- `.tegrastats.log`와 `.sys.csv`에는 호스트 이름·사용자 이름·IP·MAC이 없었다.
- 외장하드의 `_info/`와 `BAGS_INDEX`는 공유본에 넣지 않았다.

## 5. 그림

- `data/real_bags_20261204/fig_cmd_vs_odom.png`: `fwd_v4_20261204T222546`의 `/cmd_vel`과 `/odom` 선속도·각속도 시계열(위아래 두 칸).
- 크기 93,661 bytes (512 KB 이하). PIL로 열어 1198×694, RGBA, 비어 있지 않음(비흰 픽셀 91,230개)을 확인했다. PNG에 `tEXt`/`iTXt`/`zTXt` 청크와 로컬 경로 문자열이 없다.

## 6. .gitignore 확인

- 저장소 루트 `.gitignore`는 `data/`와 `*.mcap`을 막지 않는다. `experiments/real_bags_share/.gitignore`는 `in/`, `tmp/`, `run*.log`, `__pycache__/`만 막는다.
- 그래서 `git add -f` 없이 일반 파일로 커밋했다. Git LFS와 `.gitattributes`는 쓰지 않았다.

## 7. 한계 / 미확인

- 검증·크기·개인 정보 점검은 각각 1회 실행한 값이다(미확인). 검증은 결정적이지만 반복 측정은 하지 않았다.
- zstd 압축 크기는 실제 재작성 결과다. 표의 MB는 10^6 bytes 기준이다.
- 개인 정보 점검은 패턴 검색이다. 패턴에 걸리지 않는 정보가 없다는 증명은 아니다.
- 원본 영상과 큰 배열을 빼서 이 공유본만으로 인지·지도 재생은 불가능하다.
- `v4_20261204T221725`의 "198 s 부근 0.9 m 점프"는 직접 확인하지 못했다. 대신 `/odom` 위치 최대 계단 0.061 m(95.9 s, 0.5 s 끊김 구간), 끊김을 뺀 정상 구간 0.040 m(87.2 s), `/lf/pose` 0.102 m(59.2 s), 87.2 s의 `/odom` 선속도 1.87 m/s 튐을 확인했다. README에는 이 사실을 그대로 적었다.
- `5_v4_failed` 4개는 정상 주행이 아니라 실패 기록이다. README에 그렇게 표시했다.
- 원본 `fwd_20261204T204355`(끝이 잘린 파일)는 이번 14개에 없어 다루지 않았다.

## 8. 실행한 명령

```bash
nice -n 19 python experiments/real_bags_share/rewrite_share.py
nice -n 19 python experiments/real_bags_share/verify_share.py
nice -n 19 python experiments/real_bags_share/privacy_scan.py \
  --root data/real_bags_20261204 --mcap \
  --discover-from experiments/real_bags_share/in/bags_ext --strict
python experiments/real_bags_share/plot_cmd_vs_odom.py
```
