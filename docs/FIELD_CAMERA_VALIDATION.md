# 카메라 피치 도구 독립 검증 입력

한 폴더에 원본 640×480 카메라 이미지(PNG 권장)와 `angles.csv`를 넣는다. 차량을 정지시키고 매 이미지에 차축 앞 0.50, 1.00, 1.30 m의 테이프 세 줄이 보이게 한다. 이미지를 리사이즈하거나 왜곡 보정하지 않는다. 기존 캘리브레이션을 사용한 경우 입력 YAML도 함께 보관한다.

```csv
image,body_pitch_deg,mount_pitch_deg
neutral.png,0.33,0.00
tilt_up.png,0.33,1.00
tilt_down.png,0.33,-1.00
```

- `image`는 폴더 안 상대 경로다. 헤더와 열 순서는 예시를 따른다.
- `body_pitch_deg`는 촬영 당시 차체의 정지 IMU 피치다. 위쪽이 양수이며 도 단위다. 검사 명령의 입력이다.
- `mount_pitch_deg`는 각도계나 각도를 아는 지그로 따로 측정한 카메라 광축의 차체 기준 장착 피치다. 위쪽이 양수이며 도 단위다. 검증 비교에만 쓴다. 바닥 기울기나 IMU 영점 오차가 있는 현장 데이터에서는 카메라 광축의 **바닥 기준** 피치도 따로 기록한다. 이때 출력과 비교할 기준은 바닥 기준 광축 피치에서 입력 IMU 피치를 뺀 값이다.

저장소 루트에서 워크스페이스를 source한 뒤 실행한다. 현재 캘리브레이션이 있다면 `LF_CAMERA_CALIB`에 그 YAML의 절대 경로를 설정한다. 내장 캘리브레이션으로 검사하려면 `unset LF_CAMERA_CALIB`를 먼저 실행한다.

```bash
fixture=/absolute/path/to/camera_fixture
while IFS=, read -r image body_pitch_deg mount_pitch_deg; do
  printf '\n%s | 장착 기준 %s deg\n' "$image" "$mount_pitch_deg"
  python3 experiments/jetson/check_camera_pitch.py \
    --image "$fixture/$image" --body-pitch-deg "$body_pitch_deg" || exit "$?"
done < <(tail -n +2 "$fixture/angles.csv")
```

출력 `pitch:`는 **라디안 단위의 절대 장착 피치**다. 180/π를 곱해 각도 기준과 비교한다. 이미지별 세 거리의 보정 전·후 오차와 기준 각도 대비 오차를 기록하고, 스크립트가 값을 출력하지 못한 이미지도 기록한다.
