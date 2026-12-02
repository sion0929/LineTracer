# Jetson Orin Nano 인지 벤치마크

Isaac 실행 폴더의 `camera.mp4`와 `perception_log/`를 Jetson에 복사한다. 저장소 루트에서 Python 3.10 이상과 MP4를 읽을 수 있는 OpenCV(`cv2`), NumPy로 실행한다. Isaac 기본 카메라 설정에서는 ROS, PyYAML, SciPy가 필요 없다.

```bash
RUN=/path/to/base_tile_050
unset LF_CAMERA_CALIB LF_PERCEPTION_LOG
LF_X_FAR=1.3 LF_Y_HALF=0.8 PYTHONPATH=src/line_follower \
  python3 experiments/eval/stage_bench.py "$RUN"

LF_X_FAR=2.2 LF_Y_HALF=1.2 PYTHONPATH=src/line_follower \
  python3 experiments/eval/stage_bench.py "$RUN" --params experiments/isaac/params/hillview.yaml
```

- 처음 300프레임만 확인하려면 `--frames 300`을 붙인다. `--params`는 `rule.yaml` 위에 적용하며, 저장소의 ROS YAML처럼 스칼라와 한 줄 목록을 지원한다.
- `perception+map` p95를 30 Hz 예산인 33.3 ms와 비교한다. 실제 `PerceptionStage.process()`와 `LineMap`을 한 프로세스에서 실행하므로 분리 노드 통신 시간은 측정 범위 밖이다. `total`은 이 시간에 MP4 디코딩을 더한 값이다. 입력 조립, IoU 계산과 최종 로그 flush는 프레임 시간에서 제외한다.
- 기본값은 정제 지도까지 갱신하고 `hillview.yaml`은 정제 지도를 끈다. 장애물 검출 시간은 `obstacle_detect: true`일 때 기록한다. 실제 로그 기록 비용을 재려면 `LF_PERCEPTION_LOG`를 입력 실행 폴더 밖의 빈 경로로 지정한다.
- 영상의 `k/fps`와 가장 가까운 로그에서 자세·피치·고도를 가져온다. 원시 자이로가 없어 로그 피치 변화로 흔들림을 추정한다. IoU는 로그에서 평지로 분류된 프레임의 공통 BEV 영역에서 계산한다. MP4 압축과 로그 시각 차이도 IoU에 영향을 준다.
