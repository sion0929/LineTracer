# Isaac 두 접점 차체 피치

기준 커밋은 `f85f6e1a` (`integ/20261202`)다. `ISAAC_PITCH_MODEL=two_contact`를 설정하면 차축과 뒤 캐스터 중심에서 지면 높이를 읽는다. 캐스터 좌표는 차축에서 차체 진행방향 뒤로 0.177 m다. 코가 올라가는 방향을 양수로 두고 다음 식을 적용한다.

```text
pitch = atan2(z_axle - z_caster + ISAAC_CASTER_GAP, -ISAAC_CASTER_X)
body_z = z_axle + clearance
```

차체 좌표에서 캐스터 바닥은 구동륜 바닥보다 1 mm 높다. 평지에서 뒤 캐스터가 닿으려면 코가 들려야 하므로 정지 피치는 +0.3237°다. 이전 식은 간격을 빼 평지 피치의 부호가 반대였다. Gazebo의 기존 평지 IMU 기록 중앙값은 +0.303~+0.305°였고 follower의 `REST_PITCH`는 +0.33°다 (`9d01e9aa:experiments/reports/rest_pitch_bias.md`). 같은 경사면에서 간격이 0이면 두 접점 피치는 경사각과 같다.

차축을 기준으로 차체를 지지하므로 차체 높이는 차축 지면 높이에 스폰에서 계산한 여유 높이를 더해 구한다. `atan2` 근사에서는 0.177 m를 수평 거리 `L`로 두고, 뒤 접점 조건 `z_caster = z_axle + gap − L·tan(pitch)`를 피치로 만족시킨다. 명령 주행·일반 재생·교란 재생은 같은 피치 계산을 거치며, 카메라의 차체 마운트와 기본 IMU 자세가 이 피치를 사용한다. 설정된 `ISAAC_NOISE`는 IMU에 계속 적용된다.

## Follower 입력의 변화

![tile_004 언덕 구간에서 기본 모델과 두 접점 모델의 차체 피치](two_contact_pitch.png)

`tiles60/tile_004`의 중심선을 `Replay.at_tick()`으로 1 mm 간격으로 샘플링했다. 가로축 원점은 오르막 시작이고, 실선 세로선은 차축이 각 경계를 지나는 위치, 점선 세로선은 뒤 캐스터가 지나는 위치다. 오르막·평대·내리막은 각각 0.44 m, 평대 높이는 0.06 m다. 표에는 맵 기하로 계산한 구간 경계와 대표 피치를 정리했다.

| 차축 위치 | 두 접점 모델의 원시 피치 |
|---|---|
| 접근 평지 | +0.324° |
| 오르막 시작부터 0.177 m | +0.324° → +8.083° |
| 두 접점 모두 오르막 | +8.083° |
| 평대 진입 직후 0.177 m | +8.083° → +0.324°. 진입 8.85 cm 지점은 +4.223° |
| 두 접점 모두 평대 | +0.324°. 내리막 진입 전까지 0.263 m |
| 내리막 진입 직후 0.177 m | +0.324° → −7.447°. 진입 8.85 cm 지점은 −3.578° |
| 두 접점 모두 내리막 | −7.447° |
| 내리막 끝에서 평지 진입 후 0.177 m | −7.447° → +0.324° |

기본 모델은 경계 전후 1 cm에서 피치가 바뀌며, 오르막 +7.765°, 평대 0°, 내리막 −7.765°를 보였다. 두 접점 모델에서는 각 경계 이후 17.7 cm 동안 자세가 변하고, 카메라 시선과 IMU 피치 및 피치 각속도도 이 변화에 따라 달라진다. 이 모델은 접점 높이로 순간 자세를 계산하는 운동학 근사다. Gazebo의 질량·관성·접촉에 따른 요동은 이 시험 범위 밖이다.

V10의 `deck_crest_deg: 1.0`은 기존 Isaac의 계단형에 가까운 피치로 튜닝됐다. 가령 두 접점 모델의 원시 피치는 내리막 시작 약 2.3 cm 뒤에 모델 자체의 정지 피치에서 1° 벗어난다. Follower의 실제 가드 발동은 `slope_state`, `rest_pitch`, 필터 피치에도 의존한다. V10 가드의 발동 시점과 투영 결과는 폐루프에서 확인해야 한다.

## 실행

```bash
ISAAC_PITCH_MODEL=two_contact ISAAC_CASTER_X=-0.177 ISAAC_CASTER_GAP=0.001 \
  bash experiments/isaac/run_isaac_drive.sh --run-split \
  --map experiments/worlds/suites/tiles60/maps/tile_004.json \
  --out experiments/results/two_contact_tile_004
```

`ISAAC_CASTER_X`는 차축 기준 뒤쪽 좌표(m, 음수), `ISAAC_CASTER_GAP`은 차체 좌표에서 캐스터 바닥이 구동륜 바닥보다 높은 거리(m)다. 두 변수는 예시 값이 기본이므로 생략할 수 있다. 시작 스크립트가 호스트의 `python.sh`를 환경 상속으로 실행하므로 Docker 쪽 환경변수 전달은 필요 없다. `ISAAC_PITCH_MODEL`을 생략하거나 `off`로 지정하면 기존 2 cm 차분을 쓴다.

## CPU 검증

- `nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -m pytest -q experiments/isaac/tests/test_two_contact_pitch.py`로 17개 단위 테스트가 통과했다. 평지·경사각·평대 진입·네 경계의 전이에서 피치와 차축 기준 높이를 확인했다. 캐스터 설정과 yaw, 맵 스폰·명령 주행·두 재생 경로, renderer 입력과 IMU 패킷의 피치도 확인했다.
- 기존 Gazebo `tiles_sanity/05_01/telemetry.csv` (`tile_004`)에서 유한한 `t,cmd_v,cmd_w` 802행을 읽었다. 0–48.848 s를 30 Hz로 샘플링해 각 틱에 직전 기록 명령을 유지하고, 최초 기록 전에는 정지 명령을 넣었다. 임시 CPU 스크립트는 `git show f85f6e1a:experiments/isaac/drive_core.py`로 기준 모듈을 불러왔다. 두 버전의 `drive()`에 같은 패킷을 공급하고 스코어러의 조기 종료를 기록 종료 조건으로 바꿨다. 카메라 출력 대신 빈 픽셀을 사용하고 renderer에 전달된 `x,y,z,pitch,yaw`를 틱마다 `struct.pack("!5d", ...)`로 비교했다. 미설정 및 명시적 `off` 각각 1,466/1,466틱 비트 일치. 공통 SHA-256은 `9ff4b92f79131b9a1cdae0f61dbaa209f6df4fb0f77458773b2beadb86a984a7`이다. 재생 자세의 높이 범위는 0.01–0.07 m였다.
- 아래 통합 pytest는 293개 통과, 1개 건너뜀, anyio 지원 중단 경고 1개를 기록했다. 기존 Isaac 맵 로드 테스트에는 로컬의 생성된 `decoy_0000.json`을 임시 링크로 제공했다.
- `nice -n 19 bash -n experiments/isaac/run_isaac_drive.sh` 통과. 호스트 실행 줄과 `python.sh`의 환경 상속을 코드로 확인했다.

```bash
nice -n 19 env -u ISAAC_PITCH_MODEL -u ISAAC_NOISE CUDA_VISIBLE_DEVICES= \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1 \
  PYTHONPATH=.:src/line_follower /home/rvlab/miniforge3/envs/lf_b_dl/bin/python \
  -m pytest -q experiments/isaac/tests src/line_follower/test
```

Isaac·Gazebo 신규 실행, GPU 실험, ROS 런타임 및 완주율 비교는 안 돌림.
