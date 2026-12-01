#!/usr/bin/env python3
"""bench.py follower: run_judge.py + the ground-truth obstacle oracle (TEST HARNESS ONLY).

The oracle (experiments/planning/obstacle_oracle.py) publishes /perception/obstacles from the
simulator truth so the planner's obstacle avoidance can be tested before perception detects
obstacles. Never use in a competition run (R1).
  python3 experiments/bench.py MAPS --backend obstacle \
      --follower experiments/planning/run_judge_obs.py --profile 'judge=-p planner:=judge' ...
"""
import os
import runpy
import subprocess
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
oracle = subprocess.Popen([sys.executable, str(here / 'obstacle_oracle.py'),
                           *os.environ.get('LF_ORACLE_ARGS', '').split()])
try:
    sys.argv[0] = str(here / 'run_judge.py')
    runpy.run_path(sys.argv[0], run_name='__main__')
finally:
    oracle.terminate()
