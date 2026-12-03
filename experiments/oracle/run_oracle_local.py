#!/usr/bin/env python3
"""DEV ONLY: run_oracle.py's ground-truth route, published as judge's /lf/local_path.

Never part of the submission (it reads Gazebo ground truth through gz-transport). run_oracle's
OracleNode overrides node.replan, so judge's own replan (which publishes /lf/local_path) does not
run under the plain oracle. Here replan() sets the oracle route, then judge builds the local path
from node.path and publishes it (JudgePlanner.publish_local_path, planning/judge.py), every
point observed (confidence 1.0: the oracle stands for perfect perception); in
control_external mode /lf/path (end state + finish T) follows as in FollowerNode.replan. With the
C++ mode overlay the C++ local_path_controller (started here as in run_user.py) drives on a
perfect path: control tuning, docs/superpowers/specs/2026-12-02-local-path-control-design.md 12.

  ORACLE_LEVEL=1 FOLLOWER=experiments/oracle/run_oracle_local.py JOBS=7
  PROFILES='oracle_cpp=--params-file /ws/src/line_follower/config/local_cpp.yaml'
  experiments/control/bench.sh out/lpc_or12 10 $(cat experiments/control/decoy12.txt)
  (one shell command, in the lab container at /ws; planner must be judge: local_cpp.yaml sets
  it, a Python profile adds -p planner:=judge)
"""
import os
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_oracle  # noqa: E402  (also puts line_follower, ros_args and user_base on sys.path)
from cpp_control import CppController  # noqa: E402
from ros_args import node_scoped  # noqa: E402


class OracleLocalNode(run_oracle.OracleNode):
    def __init__(self):
        super().__init__()
        if not hasattr(self.planner, 'publish_local_path'):
            raise SystemExit('run_oracle_local.py needs planner: judge (it publishes /lf/local_path)')
        # Perfect perception: every oracle point is observed. JudgePlanner._near_line(pts, radius)
        # returns one bool per point (a camera map line within radius); off the camera map judge
        # would mark the oracle points as memory (0.6) and cap the C++ speed at v_memory. This
        # instance only; planning/judge.py stays untouched.
        self.planner._near_line = lambda pts, radius: [True] * len(pts)
        self.local_logged = False

    def replan(self):
        run_oracle.OracleNode.replan(self)
        self.planner.publish_local_path()
        if self.ext is not None:
            self.ext.publish_path()
        if not self.local_logged and self.planner.last_local is not None:
            self.local_logged = True
            pts = self.planner.last_local['points']
            seen = sum(1 for p in pts if p[3] >= 1.0)
            self.get_logger().info(
                f"ORACLE /lf/local_path published ({len(pts)} points, {seen} observed)")


def exit_with_parent(cpp):
    """run_oracle.exit_with_parent, but stop the C++ node first: left running it would keep
    publishing /cmd_vel and drive the next run's robot on this ROS domain."""
    parent = os.getppid()

    def watch():
        while os.getppid() == parent:
            time.sleep(0.5)
        cpp.stop()
        os._exit(0)
    threading.Thread(target=watch, daemon=True).start()


def main():
    cpp = CppController(node_scoped(sys.argv[1:]), str(run_oracle.PKG / 'config' / 'follower.yaml'))
    run_oracle.exit_with_parent = lambda: exit_with_parent(cpp)
    run_oracle.main(OracleLocalNode)


if __name__ == '__main__':
    main()
