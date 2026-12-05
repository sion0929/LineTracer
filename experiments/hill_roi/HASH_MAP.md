# 커밋 해시 대응표 (공개 전 그림 정리)

이 가지는 올리기 전에 이력에서 그림 파일을 뺐다: 실차 카메라 화면이 그대로 든 `experiments/hill_off/figs/fig_bag_*` 8개 파일(두 장에 사람이 찍힘)과 `experiments/hill_roi/fig_roi_area.png`의 옛 판(위쪽을 어둡게만 가림, 다음 커밋의 가린 판으로 바꿈). 그 밖의 파일은 커밋마다 내용이 같다(`src/`, 시험, 설정 포함). 이력을 다시 썼기 때문에 세 번째 커밋부터 해시가 바뀌었다.

문서(검토 기록, 결과 문서)와 폐루프 배치 폴더 이름, 실차 시작 로그의 `code=`에 적힌 해시는 **옛 해시**일 수 있다. 아래 표로 바꿔 읽는다. 옛 해시의 커밋은 공개 저장소에 없다.

| 옛 해시 | 이 가지의 해시 | 커밋 제목 |
|---|---|---|
| `26b2da62` | `26b2da62` | [T-우리] Inventory hill-only perception and map handling |
| `3fdc9a40` | `3fdc9a40` | [P] Add hill_off switch to skip all hill-only perception and map handling |
| `3baa3716` | `b6315335` | [T-우리] Replay real bags and official_real for hill_off discrimination |
| `c502383a` | `7c3a639e` | [P] Remove the hill-only rule_hill and rule_plane perception plugins |
| `0ff22a50` | `81eea402` | [P] Remove hill terrain/slope perception and hill map protection |
| `568521db` | `c2d1f11e` | [P] Remove hill elevation, wheel-slip and hill-only node parameters |
| `5f9ac67a` | `99ba864c` | [T-우리] Record the hill-removal result and post-deletion equivalence |
| `9f4b8b0b` | `6f587454` | [T-우리] Review hill-removal deletion and remeasure real bags over use segments |
| `a4a5fca9` | `3e84f517` | [I] Merge main V4(P3) into the hill-removal branch (no rocking view limit) |
| `0e1884da` | `390c25a3` | [T-우리] Replay real bags before/after deleting the hill algorithm; IMU pitch on/off |
| `580f80fe` | `74471e25` | [T-우리] Fix the gate for deleting hill view limits and cropping the ROI |
| `5fe2a623` | `77ae8cbe` | [P] Remove the rocking view limit and stale hill keys from configs and docs |
| `1809d5fd` | `214fe9c7` | [P] Warp and filter only the fixed-view ROI crop |
| `4108ee3c` | `0c13b334` | [T-우리] Verify the fixed view and ROI crop on real bags and official frames |
| `6d99d398` | `030528e2` | [T-우리] Hide the whole camera area above the ROI in fig_roi_area |
| `a12c3615` | `f0781121` | [T-우리] Review hill view deletion and ROI crop |
| `53e6e4fe` | `799d823f` | [D] Apply review C2: drop stale hill docs and hill-only tools |
| `9c2eb250` | `f1e252cd` | [T-우리] Ignore local bag links and run logs in hill_roi |
| `33053e1c` | `9e07cc75` | [T-우리] Review C4: hill deletion follow-up and broken hill tools |
| `59056256` | `29792153` | [T-우리] Remove broken hill eval tools; drop map_hill_elev from v10/stage_bench |
| `26e4b544` | `493d26b5` | [P] Align scaled ROI crop origin and fall back when ROI crosses camera plane |
| `7a033a8e` | `8a7ac4de` | [D] Update perception prompt default version to V10 and hill-deletion note |
| `d32b3bd4` | `37688d8f` | [T-우리] Record review C4 follow-up: hashes, pytest, tool cleanup |
| `52baa091` | `8d4dfd01` | [D] Scrub local paths and work prompts from the hill-deletion branch |
| `b5e728d0` | `099f4cd8` | [T-우리] Review C7: ROI guards, tool cleanup and path scrub |
| `658bdb2a` | `e0d7c2f9` | [P] Real camera calibration measured on 12-05 as the real-robot default |
| `c1fdf5fb` | `71eda37c` | [T-우리] Record the 12-05 calibration checks under the runtime path |
| `f1564cdb` | `b4e471ce` | [T-우리] Review KCR: 12-05 calibration as the real-robot default |
| `7de7aeef` | `a2b56359` | [P] Pin the measured calibration constants in the test and fix wording |
| `19b28750` | `1636697e` | [T-우리] Record the pre-push scrub of the hill-deletion branch |
| `53d32d52` | `12a8830f` | [T-우리] Review AN2: independent re-score of the hill-deletion closed-loop batch |
| `ce052a25` | `e929d7e7` | [D] Match the ground-pose frame count in the measured-values table |
| `50466bb7` | `089c6d2e` | [T-우리] Score the supplementary fork-enabled closed loop and finalize the record |
| `324ea9a7` | `94f6bc82` | [D] PR body draft: local CI result, Jetson replay throughput, launch check scope |

이 표 뒤에 더해진 커밋(이 파일을 넣은 커밋부터)은 옛 해시가 없다.
