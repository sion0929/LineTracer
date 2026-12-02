#!/usr/bin/env python3
"""bench.py follower: run_judge.py (follower + perception log) plus the robot camera recorded to
<run dir>/camera/ (JPEG every 2nd frame, stamps.txt = sim time [s] per file), for driving videos
(experiments/planning/local_path_video.py --camera).  Evaluation only: the recorder just listens
to /camera/image_raw, the follower is unchanged.

  python3 experiments/bench.py MAPS --follower experiments/planning/run_judge_cam.py --profile 'judge=-p planner:=judge' ...
"""
import os
import runpy
import subprocess
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
ros = os.environ.get('ROS_LOG_DIR')
if ros:
    out = Path(ros).parent / 'camera'
    subprocess.Popen([sys.executable, str(here / 'cam_recorder.py'), str(out)], start_new_session=False)
sys.argv[0] = str(here / 'run_judge.py')
runpy.run_path(sys.argv[0], run_name='__main__')
