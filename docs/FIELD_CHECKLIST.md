# 대회 당일 차량 점검 · 트랙 없이 20분

**1–3단계는 대회 전에 차량만으로 가능하다.** 줄자, 무광 검정 테이프(폭 2–3 cm), 평평하고 밝은 바닥 2 m, 저속 텔레옵과 정지 수단을 준비한다. 거리는 **구동 바퀴 차축 중앙**에서 잰다. Jetson의 저장소 루트에서 Jazzy와 빌드한 워크스페이스를 source한다.

**1. 센서 기동 · 2분.** follower를 끈 상태에서 아래 두 명령을 별도 터미널에서 실행한다. 이미 기동 중인 드라이버는 재사용한다. 영상·IMU·오도메트리 중 하나라도 안 들어오면 연결을 확인하고 점검을 중단한다.

```bash
ros2 run line_follower csi_camera --ros-args -p exposure_ns:=8333333
ros2 run turtlebot3_node turtlebot3_ros -i /dev/ttyACM0 --ros-args \
  --params-file "$(ros2 pkg prefix --share turtlebot3_bringup)/param/waffle_pi.yaml"
```

**2. 카메라 피치 · 10분.** 가능하면 경기장 출발 지점 근처에서 실제 출발 방향으로 검사한다. 출발 바닥의 기울기와 IMU 장착 오차가 함께 반영된 피치를 얻을 수 있다. 이음매나 경사 변화가 없는 바닥에서 차축 앞 0.50, 1.00, 1.30 m에 차축과 평행한 테이프를 붙인다. 각 띠는 차량 중심선 양옆으로 각각 15 cm 이상 뻗게 한다. 그림자를 치우고 차량을 세워 둔 채 실행한다.

```bash
python3 experiments/jetson/check_camera_pitch.py
# 저장한 원본 영상으로 검사할 때 (0.33은 예시, 촬영 당시 정지 IMU 값 사용)
python3 experiments/jetson/check_camera_pitch.py --image frame.png --body-pitch-deg 0.33
```

세 띠의 보정 후 오차가 각각 ≤ 3 cm이고 스크립트가 `pitch:`를 출력하면 통과다. 보정 전부터 모두 ≤ 3 cm면 기존값을 둔다. 필요하면 기존 캘리브레이션 YAML을 복사해 **출력된 절대값**을 최상위 `pitch`(라디안, 위쪽이 +)에 쓴다. 기존 파일이 없으면 `pitch` 한 줄로 새 파일을 만든다. `export LF_CAMERA_CALIB=/절대경로/현장카메라.yaml` 후 같은 검사에서 보정 **전** 오차가 모두 ≤ 3 cm인지 확인한다. 실패하면 이전 파일로 돌아간다. 처음에 파일이 없었다면 `unset LF_CAMERA_CALIB`로 내장값에 복귀한다. [vision.py](../src/line_follower/line_follower/vision.py)는 프로세스 시작 시 이 파일을 읽는다. 검사 BEV는 1.30 m 띠가 잘리지 않도록 2.50 m까지 투영한다. 높이 0.103 m에서 1° 오차의 거리 민감도는 0.36/0.70/1.00/1.30 m에서 약 1.5/6.8/14.6/25.6 cm다.

사진을 별도로 검증할 때는 [이미지 폴더와 각도 메타데이터 형식](FIELD_CAMERA_VALIDATION.md)을 따른다.

**3. 직진 오도메트리 · 5분.** 테이프로 2.00 m 간격을 표시한다. follower를 끄고 `python3 experiments/jetson/check_odom_scale.py`를 실행한다. 차축을 시작선에 맞추고 20초 정지 후 Enter, 텔레옵으로 약 0.05 m/s 직진해 끝선에 차축을 맞추고 정지 후 Enter를 누른다. 같은 방향으로 2회 실행하고, 방향 변화 > 2° 또는 슬립 보정이 있던 주행은 다시 잰다. 배율은 **follower 누적 m ÷ 줄자 m**다. 두 배율 차가 ≤ 0.01이면 0.98–1.02 밖이어도 두 값과 평균을 기록하고 평균을 계산기에 넣는다. 차가 > 0.01이면 원인을 확인해 다시 재고, 두 측정이 계속 불일치하면 결승 거리 기본값을 유지한다.

누적 거리는 OpenCR 엔코더 기반 `/odom`의 XY 이동량을 슬립 보정한 값이다. Isaac의 약 4.1% 차이는 주로 코너에서 생긴 중심선 대비 경로 단축이므로 실물 배율에는 넣지 않는다. [로그 근거](../experiments/reports/field_odom_20261202.md)

**4. 결승 거리 · 3분.** 공식 트랙 15.70 m, 교차점 10.23/13.42 m. 기존 리플레이에서 결승 래치는 누적 14.17/14.37 m, T 관측 구간은 14.17–14.95 m였다. 아래 `1.000`을 실측 배율로 바꾼다. 계산기는 마지막 교차점과 T 관측 종료 사이의 중점과 양쪽 여유를 출력한다. T 관측 기록이 없으면 길이의 95%를 보수적 상한으로 쓴다.

```bash
python3 experiments/jetson/finish_min_dist.py 15.70 13.42 1.000 --finish-window-end 14.95
```

배율 1.000이면 제안은 14.185 m(양쪽 각 0.765 m), 기본 14.0 m의 여유는 +0.580/+0.950 m다. 양쪽 여유가 각 0.20 m 이상인 후보를 트랙에서 검증하려면 아래 `X`를 소수점이 있는 숫자로 바꾼다. 수동 텔레옵·개별 드라이버를 종료하고 실행한다.

```bash
printf 'follower_node:\n  ros__parameters:\n    finish_min_dist: X\n' >/tmp/lf-finish.yaml
ros2 launch line_follower robot.launch.py extra_params:=/tmp/lf-finish.yaml
```

시작 `settings:`의 `calib=`, `mount_pitch=`, `finish_min_dist=`를 확인한다. 틀리면 이전 캘리브레이션과 오버레이 없는 실행으로 복귀한다. 트랙 없이 시작 로그를 볼 때는 출발 대기 20초 안에 Ctrl+C로 종료한다. 교차점 오검출, 경사로·코너 주행, 결승 래치와 정지는 트랙에서 확인한다. 거리 기준에 막힌 T 후보의 `finish T candidate ignored` 로그는 판단 쪽 변경이라 integ-proposal 브랜치에만 있다(인지 브랜치에는 없음).
