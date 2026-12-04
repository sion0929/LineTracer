# Add image-free real bags of 2026-12-04 for the control team

## 무엇을 넣나

- 제어 담당이 쓸 2026-12-04 실물 주행 bag 14개를 `data/real_bags_20261204/`에 넣는다.
  - `0_old_code` 4개, `4_v4_autonomous` 4개, `5_v4_failed` 4개, `3_spin_test` 2개.
- 카메라 영상(`/camera/image_raw`)과 큰 배열(`/lf/perception/frame`, `/lf/map`, `/lf/map/patch`)만 빼고, 나머지 작은 토픽은 전부 남겼다.
  - `/cmd_vel`, `/lf/cmd_vel_gated`, `/odom`, `/lf/odom0`, `/imu`, `/lf/pose`, `/lf/path`, `/battery_state`, `/mission/*`, `/gcs/*` 등 bag마다 있던 그대로다.
- MCAP은 zstd 청크 압축이고, 바이트·시각·스키마·채널 메타데이터는 원본과 같다.
- 옆 부가 파일(디스크·메모리 기록, 녹화 로그, `run_metadata.json`)은 `sidecars/`에 모아 개인 정보·절대 경로를 정리했다.

## 왜

- 원본 29개는 MCAP 119.53 GB라 그대로 공유할 수 없다. 제어 담당에게 필요한 것은 영상이 아니라 명령·주행 궤적·IMU·경로다.
- 영상과 큰 배열을 빼면 14개 합계가 **11.533 MB**, 가장 큰 파일이 **2.290 MB**다. 파일 하나 50 MB, 합계 300 MB 기준을 모두 통과한다.
- 제어 담당이 실제 주행에서 명령과 실제 속도가 어떻게 어긋났는지, OpenCR 자체 움직임과 odom 원점 문제가 언제 있었는지 직접 볼 수 있게 한다.

## 어떻게 쓰나

```bash
ros2 bag info data/real_bags_20261204/4_v4_autonomous/fwd_v4_20261204T222546
ros2 bag play data/real_bags_20261204/4_v4_autonomous/fwd_v4_20261204T222546 --clock
```

- `line_follower_interfaces` 메시지는 `src/line_follower_interfaces`를 빌드해야 읽힌다.
- 스키마 없이 raw 바이트만 보려면 `rosbags`의 `Reader`로 토픽·시각·길이를 읽으면 된다. README에 3줄 예시가 있다.
- 대표 그림 `fig_cmd_vs_odom.png`는 `fwd_v4_20261204T222546`의 명령 대 실제 속도를 보여 준다.

## 주의

- `5_v4_failed/` 4개는 정상 주행이 아니라 **실패 기록**이다. 정상 주행 통계에 섞지 않는다.
- OpenCR이 명령 없이 움직인 구간이 있다. `/cmd_vel`이 0인데 `/odom`이 0.1–0.4 m/s로 간 구간을 README에 bag 이름·시각으로 적었다.
- `/odom` 원점이 0이 아니거나 크게 점프한 bag이 있다. `20261204T091104_b9fddc88`은 시작 위치가 (−3477.51, 7822.17) m이고 68.60 s에 (0, 0)으로 크게 점프한다. `fwd_v4_20261204T230356`은 (12.68, 7.30) m에서 시작해 지도 밖이었다.
- 안내받은 `v4_20261204T221725`의 198 s 부근 0.9 m 점프는 직접 확인하지 못했다. README에는 확인한 값(위치 최대 계단 0.061 m(95.9 s), 87.2 s 속도 1.87 m/s 튐)만 적었다.
- `rev_v4_20261204T223206`은 노드가 두 벌 겹쳐 돌아 뺐다.

## 빠진 것

- 카메라 영상, 인지 마스크, 지도 배열이 없어서 이 공유본만으로 인지·지도 재생은 할 수 없다.
- `1_teleop` 9개(`/cmd_vel` 없음), `2_sensor_measure` 4개(카메라·IMU·odom 측정 세션이라 제어 주행 기록이 아님), `v4a_20261204T220558`(내용 미확인)은 제외했다.
- 검증·크기·개인 정보 점검은 1회 실행 값이다(미확인). 자세한 표와 한계는 `experiments/real_bags_share/RESULT_S2.md`에 있다.
