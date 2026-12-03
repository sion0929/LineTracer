"""control_external: the C++ local_path_controller drives, follower_node feeds it (spec 9)."""
from types import SimpleNamespace

import pytest

pytest.importorskip('line_follower_interfaces.msg')

from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402

from line_follower.external_control import ExternalControlLink  # noqa: E402
from line_follower.node_core import ControlLoop, declare_follower_parameters  # noqa: E402


class Recorder:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class FakeNode:
    def __init__(self):
        self.pubs, self.subs = {}, {}
        self.pose = (1.0, 2.0, 0.5)
        self.travel, self.pitch_f, self.rocking = 3.0, 0.01, False
        self.path = [(1.0, 2.0), (1.1, 2.0)]
        self.path_end, self.t_point = 't', (1.1, 2.0)
        self.v_cmd = self.w_cmd = 0.0

    def create_publisher(self, typ, topic, qos):
        self.pubs[topic] = Recorder()
        return self.pubs[topic]

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=5)))


def test_pose_path_and_cmd():
    node = FakeNode()
    link = ExternalControlLink(node)
    link.publish_pose(Time(sec=4))
    pose = node.pubs['/lf/pose'].msgs[0]
    assert (pose.x, pose.yaw, pose.travel, pose.header.stamp.sec) == (1.0, 0.5, 3.0, 4)
    link.publish_path()
    path = node.pubs['/lf/path'].msgs[0]
    assert len(path.points) == 2 and path.end_state == 't' and path.has_t_point
    assert abs(path.t_point.x - 1.1) < 1e-12 and path.header.frame_id == 'odom'
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = 0.3, 0.5
    node.subs['/cmd_vel'](cmd)
    assert (node.v_cmd, node.w_cmd) == (0.3, 0.5)


def test_no_pose_yet_publishes_nothing():
    node = FakeNode()
    node.pose = None
    link = ExternalControlLink(node)
    link.publish_pose(Time(sec=1))
    assert node.pubs['/lf/pose'].msgs == []


class Loop(ControlLoop):
    def __init__(self, external):
        self.external = external
        self.pose = (0.0, 0.0, 0.0)
        self.path = [(0.1, 0.0), (0.2, 0.0)]
        self.pruned = 0
        self.cmd_pub = Recorder()

    def get_parameter(self, name):
        assert name == 'control_external'
        return SimpleNamespace(value=self.external)

    def prune(self):
        self.pruned += 1


def test_control_external_only_prunes():
    loop = Loop(True)
    loop.control()
    assert loop.pruned == 1 and loop.cmd_pub.msgs == []


def test_control_internal_keeps_the_old_path():
    loop = Loop(False)
    loop.pose = None                     # the old control() returns at once without a pose
    loop.control()
    assert loop.pruned == 0 and loop.cmd_pub.msgs == []


def test_parameter_declared_off_by_default():
    declared = {}
    node = SimpleNamespace(declare_parameter=lambda name, value=None, *a, **k: declared.setdefault(name, value))
    declare_follower_parameters(node)
    assert declared['control_external'] is False
