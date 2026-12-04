# 인지·지도의 언덕(경사) 관련 처리 목록 (기준 main e8e51267 = 인지 V4)

작성 2026-12-04, 구현자 H1. 실제 경기장에는 언덕이 없으므로, 언덕 때문에 들어간 처리와
평지에서도 쓸모 있는 IMU 투영 보정을 구분한다. 값은 `src/line_follower/config/rule.yaml`,
`robot.yaml`, `competition.yaml`(오버레이) 및 선언 기본값(node_core) 기준.

분류:
- **[H] 언덕 전용** — 경사/정상/내리막이 없으면 하는 일이 없다. `hill_off:=true`에서 건너뛴다.
- **[I] IMU 피치·롤 투영 보정** — 평지에서도 차체 들뜸/가속 기울기를 보정하므로 유지 가능.
  `hill_off:=true`에서도 `hill_off_imu_proj:=true`(기본)면 유지.
- **[F] 평지 공용** — 언덕과 무관한 일반 기능. 건드리지 않는다.

## 1. 인지 단계 (perception/stage.py)

| # | 코드 위치 | 무엇을 하는지 | 켜지는 조건 | 관련 파라미터 (이름·기본값 → yaml 값) | 실물 경기장 쓸모 | 분류 |
|---|---|---|---|---|---|---|
| 1.1 | `perception/stage.py:30-32` | `REST_PITCH`(0.33°), `CAM_REST` = 차체 정지 피치 + 마운트 피치. 영상→BEV 투영에 쓰는 정지 자세 | 항상 | 상수 | 평지 정지 자세 기준. 유지 | [I] |
| 1.2 | `perception/stage.py:134-136` | `SlopeTracker`(경사 상태기), `HillMemory` 생성 | `PerceptionStage` 생성 시 항상 | `elev_reset_after_m` 0.0 → robot 0.3 | 언덕 상태 추적. 없으면 불필요 | [H] |
| 1.3 | `perception/stage.py:160-166` | 매 프레임 경사 상태 갱신(`flat→climb→deck→descent`), 내리막 후 평지에서 `node.elev=0` 리셋, 올라간 언덕 footprint 갱신 | 항상(상태기) | `elev_reset_after_m` 0.0 → 0.3 | 불필요 | [H] |
| 1.4 | `perception/stage.py:149-154` | 지형 투영(`terrain.line_mask_profile`)에 black-hat 테스트를 같이 쓸지 결정 (`bh`) | `hill_blackhat` true + `rule.method=blackhat` | `hill_blackhat` False | 지형 투영 자체가 없으면 불필요 | [H] |
| 1.5 | `perception/stage.py:80-84` | `level_pitch()`: IMU 필터 피치를 로봇 정지 피치 기준으로 보정. 평지/경사 판정의 공통 입력 | 항상 | `pitch_f`, `rest_pitch` | 평지 자세 기준(유지) | [I] |
| 1.6 | `perception/stage.py:191-194` | `steady`(몸 안 흔들 + 피치 작음) 판정, `node.rocking` 설정 | 항상 | `steady_rock` 0.08, `steady_pitch_deg` 3.0 | 평지 가감속 흔들림에도 쓰임(단, 아래 시야 축소는 [H]) | [I] |
| 1.7 | `perception/stage.py:199-204` | 크레스트 가드: 이 프레임 자체 IMU 피치가 임계를 넘었는데 필터 피치는 평지면 "경사로 모서리를 넘는 중"으로 보고 시야를 줄임 | `crest_guard` true | `crest_guard` False → true, `deck_crest_deg` 1.0 → rule 1.0 / robot 1.2, `steady_pitch_deg` 3.0 | 불필요 | [H] |
| 1.8 | `perception/stage.py:206-207` | `x_far`: 평지 아니면 `x_far_unsteady`(0.50 m)로 시야 축소 | `steady` 거짓 | `x_far_flat` 1.3, `x_far_unsteady` 0.50 | 흔들림 시 시야 축소는 언덕 대응. 없으면 전체 시야 | [H] |
| 1.9 | `perception/stage.py:208-210` | 경사 위에서는 `x_far_slope`(0.36 m)로 시야 축소 | `x_far_slope>0` + (팁 또는 `|pf|≥steady`) | `x_far_slope` 0.0 → 0.36 | 불필요 | [H] |
| 1.10 | `perception/stage.py:211-219` | 내리막 시야 확장(`x_far_descent`), `descent_exit_guard`로 평탄화 중 확장 해제 | `x_far_descent>0` + 내리막 | `x_far_descent` 0.0, `descent_exit_guard` False | 불필요 | [H] |
| 1.11 | `perception/stage.py:222-232` | 올라간 deck 판정(`node.on_deck`), deck 위에서는 `deck_xfar`로 시야 상한 | `deck_xfar>0` + (on_deck 또는 elev>0.01) | `deck_xfar` 0.0 → 0.45 | 불필요 | [H] |
| 1.12 | `perception/stage.py:233-243` | `rise_cut`: 평지인데 전방 지면이 상승(경사로 발치)하면 선 폭 프로파일로 시야 절단 | `rise_cut_ds>0` + slope_state flat | `rise_cut_ds` 0.0, `rise_cut_s0` 0.05, `rise_cut_margin` 0.0, `terrain_calib` False | 불필요(평지엔 상승 지면 없음) | [H] |
| 1.13 | `perception/stage.py:244-252` | 오르막 오를 때 `x_far_climb`로 시야 확장, `climb_on` 판정 | `x_far_climb>0` + climb + 피치≥steady | `x_far_climb` 0.0, `climb_up_len` 0.44 | 불필요 | [H] |
| 1.14 | `perception/stage.py:255-281` | `view_switch='direct'`: 경사/팁이면 즉시 경사 시야, 정착하면 즉시 전체 시야, deck에서는 `hill_far_height`로 높이만큼 먼 거리 해상도 허용 | `view_switch='direct'` | `view_switch` '' , `hill_far_height` False, `hill_far_equiv` 1.3 | 불필요 | [H] |
| 1.15 | `perception/stage.py:282-289` | `far_add_unsteady`: 평지 흔들림 중 먼 시야는 "본 적 없는 곳만 채우기"(add-only) | `far_add_unsteady` true | `far_add_unsteady` False | 평지 흔들림용(언덕 아님) | [F] |
| 1.16 | `perception/stage.py:291-293` | `on_hill` 판정, `terrain_down_only`(내리막만 지형 투영) | `terrain_down_only` true | `terrain_down_only` False | 불필요 | [H] |
| 1.17 | `perception/stage.py:294-303` | `terrain_bend_z`: 평지라도 전방 지면이 꺾이면(발치/정상) 선 폭 지형 프로파일로 투영 | `terrain_bend_z>0` | `terrain_bend_z` 0.0 | 불필요 | [H] |
| 1.18 | `perception/stage.py:304-317` | `terrain_hill`: 경사에서 지면 높이 프로파일을 선 폭으로 추정해 BEV 투영 | `terrain_hill` true + on_hill | `terrain_hill` False, `x_far_terrain` 0.50, `terrain_calib` False | 불필요 | [H] |
| 1.19 | `perception/stage.py:319-342` | `deck_model='symmetric'`: deck 위에서 오른쪽 내리막까지 대칭 지형으로 모델링(전체 시야), `deck_edge_offset`, `deck_ramp_len_prior`, `deck_prior_near`, `deck_far_connected` | `deck_model='symmetric'` + slope_state deck | `deck_model` '' → symmetric, `deck_edge_offset` 0.0, `deck_ramp_len_prior` 0.0, `deck_prior_near` 0.0, `deck_far_connected` False | 불필요 | [H] |
| 1.20 | `perception/stage.py:343-357` | 오르막 지형 모델(크레스트 앞/뒤)로 투영, `climb_up_len` | `climb_on` | `climb_up_len` 0.44, `climb_slip` 0.0 | 불필요 | [H] |
| 1.21 | `perception/stage.py:358-369` | `imu_floor`: 경사/높이에서 IMU로 추적한 바닥 평면에 투영 | `imu_floor` true + (on_hill 또는 elev>임계) | `imu_floor` False → true, `imu_floor_min_h` 0.008 | 경사/높이 전용. 평지에선 elev≈0이라 미작동 | [H] |
| 1.22 | `perception/stage.py:387-410` | `crest_up_view`: 오르막 크레스트 너머를 add-only로 조금 더 봄 | `crest_up_view>0` | `crest_up_view` 0.0 | 불필요 | [H] |
| 1.23 | `perception/stage.py:416-420` | `slope_y_half`: 경사에서 좌우로 이 거리 밖 선을 지움(경사로 옆면/그림자) | `slope_y_half>0` + climb/descent | `slope_y_half` 0.0 | 불필요 | [H] |
| 1.24 | `perception/stage.py:421-428` | `hill_memory`: 이미 오른 언덕 footprint에서 평지 프레임의 선 기록을 지움(옆면/그림자) | `hill_memory` true + flat + hills 존재 | `hill_memory` False → true | 불필요 | [H] |
| 1.25 | `perception/stage.py:453-454` | `deck_far_crossline`: deck 먼 행의 짧은 선 끊김 메움 | `deck_far_crossline` true + deck | `deck_far_crossline` False | 불필요 | [H] |
| 1.26 | `perception/stage.py:466-467` | `map_skip_pitch_deg`: 경사로 모서리에서 피치가 크면 지도 기록을 건너뜀 | `map_skip_pitch_deg>0` + `|pf|>임계` | `map_skip_pitch_deg` 0.0 | 불필요 | [H] |
| 1.27 | `perception/stage.py:471-477` | 지도에 `slope`, `elev`를 넘겨 hill-line 보호 활성화 | 항상(map_hill_elev 등) | `map_hill_elev` False → true | 불필요(아래 지도 표) | [H] |
| 1.28 | `perception/stage.py:35-52,55-69,72-77` | `deck_far_crossline`, `_shape_filters`(지형 마스크에 평면 형상 필터), `tipped`(크레스트 가드 판정) | 위 각 조건 | 위와 같음 | 불필요 | [H] |

## 2. 경사 상태·지형 기하 (perception/slope.py, terrain.py)

| # | 코드 위치 | 무엇을 하는지 | 켜지는 조건 | 관련 파라미터 | 실물 경기장 쓸모 | 분류 |
|---|---|---|---|---|---|---|
| 2.1 | `perception/slope.py:16-143` | `SlopeTracker`: IMU 피치/이동거리/고도로 `flat/climb/deck/descent` 상태, 오르막 길이·경사·deck 가장자리·대칭 지면 모델 | stage가 매 프레임 호출 | `elev_reset_after_m`, (stage의 pitch) | 불필요 | [H] |
| 2.2 | `perception/slope.py:146-150` | `crest_ground`: 오르막 크레스트 대칭 지면 프로파일 | `crest_up_view` | — | 불필요 | [H] |
| 2.3 | `perception/slope.py:153-167` | `crest_corridor`: 크레스트 너머 새 잉크를 관측 경로 방향으로 제한 | `crest_up_view` | — | 불필요 | [H] |
| 2.4 | `perception/slope.py:170-177` | `deck_near_rows`, `descent_recovering`(내리막 평탄화 판정) | deck/descent | `descent_exit_guard` | 불필요 | [H] |
| 2.5 | `perception/slope.py:180-194` | `deck_far_connected`: deck 먼 잉크를 가까운 잉크와 연결된 것만 유지 | `deck_far_connected` | `deck_far_connected` False | 불필요 | [H] |
| 2.6 | `perception/slope.py:197-203` | `middle_band`: 경사로 중앙 띠만 유지 | `slope_y_half` | `slope_y_half` 0.0 | 불필요 | [H] |
| 2.7 | `perception/slope.py:206-236` | `HillMemory`: 오른 언덕 footprint 저장/마스크 | `hill_memory` | `hill_memory` False → true | 불필요 | [H] |
| 2.8 | `terrain.py:30-119` | 선 폭(2 cm)으로 영상 행별 3D 지면점을 얻고 조각 선형 높이 프로파일을 적합 | 지형 투영/rise_cut/terrain_bend | `terrain_calib` False | 평지에선 평면과 같아 이득 없음 | [H] |
| 2.9 | `terrain.py:122-208` | 프로파일 지면용 BEV 리맵·선 마스크(`line_mask_profile`, `_pair`, blackhat 연동) | 지형 투영 | `hill_blackhat` | 불필요 | [H] |
| 2.10 | `terrain.py:211-244` | `calibrate`/`estimate`: 선 폭 깊이 스케일 보정 및 프로파일 추정 | 지형 투영 | `terrain_calib` | 불필요 | [H] |

## 3. 지도 (line_map.py) — hill-line 보호/정리

| # | 코드 위치 | 무엇을 하는지 | 켜지는 조건 | 관련 파라미터 | 실물 경기장 쓸모 | 분류 |
|---|---|---|---|---|---|---|
| 3.1 | `line_map.py:84-88,169-172` | `hill_line` 층과 `HillMemory` 할당 | `map_hill_elev` true | `map_hill_elev` False → true | 불필요 | [H] |
| 3.2 | `line_map.py:57,153,662-680` | `map_deck_far_confirm`: deck 먼 관측 확인 상한, deck 먼 miss는 지우지 않음 | `map_deck_far_confirm>0` + deck | `map_deck_far_confirm` 0 | 불필요 | [H] |
| 3.3 | `line_map.py:91,572-576` | 관측 출처(flat/climb/deck/descent)·고도로 `is_hill` 판정 | `map_hill_elev`/관측층 | — | 불필요 | [H] |
| 3.4 | `line_map.py:601-628` | 경사/deck 표면에서 확인된 선을 `hill_line`에 기록, 평지 miss로 지워지지 않게 보호; 경사 위 평지 오검출은 근거리 빈 관측으로 제거 | `map_hill_elev` + is_hill | `map_hill_elev` | 불필요 | [H] |
| 3.5 | `line_map.py:688-695` | deck에서는 miss 확인 요구를 최소 2로 | `map_hill_elev` + deck | — | 불필요 | [H] |
| 3.6 | `line_map.py:717-727` | `weak_erased` 플래그에서 비평면(deck/hill) 관측을 약한 근거로 표시 | `map_noline_weak_keep` + 비평면 | `map_noline_weak_keep` False | `map_noline` 옵션 자체가 기본 꺼짐 | [H] |
| 3.7 | `line_map.py:747-802` | 램프 옆면 정리: climb/deck 확정 후 경사로 옆 0.26–0.37 m의 낮은 신뢰 거짓 선 제거 | `map_hill_elev` + climb/deck | `map_hill_elev` | 불필요 | [H] |
| 3.8 | `line_map.py:73,140,341-346,390` | `nl_hill`: 평지 빈 관측이 아직 없는 셀 표시(no-line LUT용) | `map_noline` | `map_noline` False | 기본 꺼짐, 언덕 축 | [H] |
| 3.9 | `line_map.py:109-110,203-267,567-570,981-1028` | `frozen`(주행한 지면 재기록 금지), `restored`(학습 복원 경로) | `freeze_passed` / restoration | `freeze_passed` False, `restore_model` '' | **언덕 전용 아님**. 판단이 읽는 지도 층. 유지 | [F] |

## 4. 노드/공유 상태 (node_core.py) — IMU 피치·고도·슬립

| # | 코드 위치 | 무엇을 하는지 | 켜지는 조건 | 관련 파라미터 (기본값 → yaml) | 실물 경기장 쓸모 | 분류 |
|---|---|---|---|---|---|---|
| 4.1 | `node_core.py:224-229` | `imu`, `rock`, `pitch_f`, `rocking` 상태 | 항상 | — | 평지 흔들림/피치 추정 | [I] |
| 4.2 | `node_core.py:232-235,391-422` | `rest_pitch_auto`: 출발 전 20 s 정지 IMU 피치 평균을 평지 기준 피치로 고정, 가속도 바이어스 측정 | `rest_pitch_auto` true | False → robot true | **평지 기준 자세** (IMU 투영 보정의 기준) | [I] |
| 4.3 | `node_core.py:339-352` | IMU 피치 적분으로 `node.elev`(바퀴 높이) 계산, `elev_deadband_deg`, `rest_pitch_track_m` | 항상(계산) | `elev_deadband_deg` 0.0 → 1.5, `rest_pitch_track_m` 0.0 → 1.0 | 고도는 언덕 전용. 단 `rest_pitch_track_m`은 평지 바이어스 추종 | [H] (elev) / [I] (baseline track) |
| 4.4 | `node_core.py:298-319` | `imu_slip`: 바퀴 미끄러짐 판정, IMU 속도로 거리 보정, `imu_slip_rate`(크레스트에서만), `imu_slip_max_s` | `imu_slip` true | False → true, `imu_slip_thresh` 0.04, `imu_slip_rate` 0.0 → 0.3, `imu_slip_k` 1.5, `imu_slip_max_s` 0.0 → 0.5 | 언덕 미끄러짐 대응. 평지에선 거의 미작동 | [H] |
| 4.5 | `node_core.py:320-325` | `climb_slip`: 오르막에서 /odom 거리를 미리 줄임 | `climb_slip>0` + 피치>2° | `climb_slip` 0.0 | 불필요 | [H] |
| 4.6 | `node_core.py:371-377` | `pitch_f`(저역), `rock`, `rock_fast`, `gyro_peak` 필터 | 항상 | — | 평지 자세/흔들림 추정 | [I] |
| 4.7 | `node_core.py:430-466` | `body_pitch_at`, `imu_pitch_at`, `pitch_at`: 영상 시각 IMU 피치 + 마운트 피치. `pitch_at`은 hill(|pitch|>3°)에서 rest로 대체, `camera_pitch_source`(imu/lowpass/hybrid/rest), hybrid는 gyro로 빠른 변화 추종 | `pitch_at` 호출 시 | `camera_pitch_source` 'imu' → robot lowpass | **평지 판 들뜸/가감속 기울기 보정** | [I] |
| 4.8 | `vision.py:21-24,52-55,87-96,99-104` | `MOUNT_PITCH`/`MOUNT_ROLL`(카메라 장착 자세), `apply_roll`, `ground_to_image`의 피치·롤 | calib 파일에 pitch/roll 있으면 | calib 값(기본 0) | **장착 정적 보정**. 평지 판 기울어짐 보정에 유지 | [I] |
| 4.9 | `vision.py:120-145,294-338`, `far_band.py:45-66` | 영상→BEV 투영·먼 밴드 검출이 `theta`(카메라 피치)를 씀 | far_band/투영 | `far_band` False | 일반 기능(피치 입력만 IMU) | [F] |
| 4.10 | `node_core.py:50,56,57,66,74,88-100,106,109-138,142-146,165,181` | 위 파라미터 선언 | — | 위 표 참조 | — | [H]/[I] |
| 4.11 | `node_core.py:615-617` | `SETTING_KEYS`(시작 로그에 찍는 키 목록)에 언덕 키 포함 | 항상 | — | 로그 표시용 | [H] |

## 5. 별도 인지 플러그인 (기본 아님)

| # | 코드 위치 | 무엇을 하는지 | 켜지는 조건 | 관련 파라미터 | 실물 경기장 쓸모 | 분류 |
|---|---|---|---|---|---|---|
| 5.1 | `perception/rule_hill.py:27-139` | `rule_hill`: 선 폭으로 경사면 점을 복원해 IPM 오차 교정 | `perception: rule_hill` | `hill.height_threshold` 0.010, `hill.min_cos_phi` 0.6, `hill.enable` True | 기본 `rule` 아니므로 미사용. 불필요 | [H] |
| 5.2 | `perception/rule_plane.py:24-139` | `rule_plane`: 선 폭으로 전방 지면 평면 피치 후보 선택, 지면 변화에서 시야 절단 | `perception: rule_plane` | `plane.*` (steps 5, margin 0.03, cutoff True, ...) | 기본 아님. 경사 대응 | [H] |

## 6. 판단·제어가 언덕 상태를 읽는 곳 (삭제하지 않음, 영향만)

| # | 코드 위치 | 읽는 것 | 영향 | 비고 |
|---|---|---|---|---|
| 6.1 | `control/rule.py:53-54` | `node.pitch_f` (|pitch|>3°), `v_hill` | 경사로에서 속도 상한 `v_hill`(0.30) | hill_off true여도 `pitch_f`는 IMU 보정 유지 시 그대로. 삭제 금지(제어) |
| 6.2 | `split/control_node.py:45-48` | `msg.pitch_f`, `msg.elev`, `msg.slope` | 노드 간 전달만; 제어 규칙은 `pitch_f` 사용 | 전선(plumbing) |
| 6.3 | `split/common.py:70-73` | `pitch_f`, `elev`, `rocking`, `slope` 전송 | 지도/판단/제어로 전달 | 전선 |
| 6.4 | `split/codec.py:17,19,73,86-87,136` | `pitch`, `imu_pitch`, `elev`, `slope` 프레임 필드, `frozen`/`restored` 층 | split 모드 동기화 | 전선 |
| 6.5 | `planning/judge.py`, `planning/rule.py`, `planning/local_path.py` | `node.map.restored`, `frozen`, `seen` (지도 층) | 경로 계획 | **언덕 상태 직접 읽지 않음**. `restored`/`frozen`은 일반 지도 층이라 유지 |
| 6.6 | `control/base.py:13` | `node.pitch_f` 문서화 | 제어 입력 계약 | 유지 |
| 6.7 | `path_map.py`, `restore.py` | `restored`/`frozen`/`seen` 층 | 지도 정제·복원 | 유지 |

## 7. 설정 파일에 들어 있는 언덕 값 (기본값 수정 금지)

| 키 | node_core 기본 | rule.yaml | robot.yaml | competition.yaml | 비고 |
|---|---|---|---|---|---|
| `v_hill` | 0.25 | 0.30 | 0.30 | (없음) | 제어 [H] |
| `imu_slip` | False | true | true | (없음) | [H] |
| `imu_slip_rate` | 0.0 | 0.3 | 0.3 | (없음) | [H] |
| `imu_slip_max_s` | 0.0 | (없음) | 0.5 | (없음) | [H] |
| `imu_floor` | False | true | true | (없음) | [H] |
| `deck_xfar` | 0.0 | 0.45 | 0.45 | (없음) | [H] |
| `x_far_slope` | 0.0 | 0.36 | 0.36 | (없음) | [H] |
| `crest_guard` | False | true | true | (없음) | [H] |
| `deck_crest_deg` | 1.0 | 1.0 | 1.2 | (없음) | [H] |
| `deck_model` | '' | symmetric | symmetric | (없음) | [H] |
| `hill_memory` | False | true | true | (없음) | [H] |
| `map_hill_elev` | False | true | true | (없음) | [H] |
| `rest_pitch_auto` | False | (없음) | true | (없음) | [I] |
| `rest_pitch_track_m` | 0.0 | (없음) | 1.0 | (없음) | [I] |
| `camera_pitch_source` | 'imu' | (없음) | lowpass | (없음) | [I] |
| `elev_deadband_deg` | 0.0 | (없음) | 1.5 | (없음) | [H] |
| `elev_reset_after_m` | 0.0 | (없음) | 0.3 | (없음) | [H] |
| 나머지 `x_far_*`, `deck_*`, `terrain_*`, `rise_cut_*`, `climb_*`, `slope_y_half`, `hill_*`, `view_switch`, `steep*` | 아래 기본값 | 없음 | 없음 | 없음 | 모두 기본값이 off/0 |

나머지 기본값: `steady_rock` 0.08, `steady_pitch_deg` 3.0, `x_far_unsteady` 0.50, `map_deck_far_confirm` 0,
`rise_cut_ds` 0.0, `rise_cut_s0` 0.05, `rise_cut_margin` 0.0, `slope_y_half` 0.0, `rock_v_cap` 0.0,
`imu_slip_thresh` 0.04, `imu_slip_k` 1.5, `imu_floor_min_h` 0.008, `map_skip_pitch_deg` 0.0,
`view_switch` '', `x_far_flat` 1.3, `hill_far_equiv` 1.3, `hill_far_height` False, `x_far_climb` 0.0,
`climb_up_len` 0.44, `x_far_descent` 0.0, `descent_exit_guard` False, `deck_edge_offset` 0.0,
`deck_ramp_len_prior` 0.0, `crest_up_view` 0.0, `deck_prior_near` 0.0, `deck_far_crossline` False,
`deck_far_connected` False, `climb_slip` 0.0, `terrain_calib` False, `terrain_hill` False,
`terrain_down_only` False, `terrain_bend_z` 0.0, `x_far_terrain` 0.50, `far_add_unsteady` False,
`hill_blackhat` False.

## 8. 스위치 설계 (2단계)

- `hill_off` (기본 false, `rule.yaml`에 넣지 않고 node_core에만 선언): true면 위 [H] 항목을 전부
  건너뛰고 `slope_state='flat'`, `elev=0`, 시야 `x_far_flat`로 평지 경로만 탄다. false면 지금과
  비트 동일.
- `hill_off_imu_proj` (기본 true): `hill_off`일 때 [I] IMU 피치/롤 투영 보정을 유지. false면
  IMU 동적 피치를 끄고 장착 피치(`REST_PITCH + MOUNT_PITCH`)로 고정.
- 판단·제어(`planning/`, `control/`) 코드와 `frozen`/`restored` 지도 층은 삭제하지 않는다.
