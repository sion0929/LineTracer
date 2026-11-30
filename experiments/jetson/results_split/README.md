# Four-node (split) timing on the Jetson Orin Nano, 2026-11-28

`robot.launch.py mode:=split camera:=false base:=false` (the real-robot path), bag `isaac-30hz-long`
(Isaac camera 640x480 bgr8 + odom, 30 Hz), V7 settings (`robot.yaml`), callback statistics from the
nodes' own 10 s log lines. Scripts: `jetson_split_bench.sh`, `jetson_split_dds.sh`, `jetson_launch_check.sh`,
`jetson_single_long2.sh`.

| Run | Images the perception node got per 10 s (of 300) | perception p95 | map p95 | planning p95 |
|---|---|---|---|---|
| V7, default DDS (`split_v7.log`) | 181-222 (about 68 %) | 11.6-12.0 ms | 11.2-12.1 ms | 3.6-4.2 ms |
| V8 map rules, default DDS (`split_v8.log`) | 168-231 | 11.7-12.4 ms | 13.1-14.0 ms | 3.4-3.7 ms |
| perception node alone, default DDS (`percep_only.log`) | 238-300 | 10.1-10.9 ms | - | - |
| V7, Fast DDS 16 MB shared memory (`split_dds_shm.log`) | **300** | 10.2-10.7 ms | - | - |
| V7, profile set by robot.launch (`launch_check_split.log`) | **300** | 10.2-10.6 ms | - | - |
| single node V7 (`single_long_v7.csv`, 150 s) | 4412 / 4500 | 19.8 ms (whole callback) | - | - |

Cause: an image (921 KB) is larger than Fast DDS's default 0.5 MB shared-memory segment, so it went as
UDP fragments; with the extra four-node traffic the best-effort image subscription lost a third of them.
`config/fastdds_shm.xml` (16 MB segment, UDP kept for other machines) is now set by robot.launch.py.
`split_v8.log` started while the V7 run's nodes were still alive (idle after its bag ended).
