# V7 Jetson timing (raw)

V7-NearBlackhat640Wide single-node replay on the Jetson Orin Nano (bag isaac-30hz, 360 frames, 3 passes),
script `jetson_wide_bench.sh`, params `bh.yaml` (robot.yaml + rule.method blackhat; vision.py wide view 1.3 m x +-0.8 m).

| pass | frames handled | callback p50 ms | p95 ms |
|---|---|---|---|
| 1 | 352/360 | 18.6 | 19.5 |
| 2 | 347/360 | 18.0 | 20.9 |
| 3 | 352/360 | 18.5 | 20.4 |

The traceback in wide_pass2.log is the node shutdown after the bag ended (context already shut down), not a run failure.
