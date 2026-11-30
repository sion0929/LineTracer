#!/usr/bin/env python3
"""bench.py follower for planning experiments: run_user.py + a perception log per run.

The log goes to <run dir>/perception_log (bench sets ROS_LOG_DIR=<run dir>/ros), so a failed
closed-loop run can be replayed offline: offline_eval.py / t_debug.py on that run directory.
  python3 experiments/bench.py MAPS --follower experiments/planning/run_judge.py --profile 'judge=-p planner:=judge' ...
"""
import os
import runpy
import sys
from pathlib import Path

ros = os.environ.get('ROS_LOG_DIR')
if ros and not os.environ.get('LF_PERCEPTION_LOG'):
    os.environ['LF_PERCEPTION_LOG'] = str(Path(ros).parent / 'perception_log')
here = Path(__file__).resolve().parent
sys.argv[0] = str(here.parent / 'user_base' / 'run_user.py')
runpy.run_path(sys.argv[0], run_name='__main__')
