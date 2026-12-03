"""control_external: the C++ local_path_controller (package line_follower_control) drives.

follower_node then publishes what that controller needs besides judge's /lf/local_path:
/lf/pose (LfPose, on every /odom) and /lf/path (LinePath: end state + finish T, after every replan),
and follows /cmd_vel for pose_at's extrapolation (as split/perception_node does).
docs/superpowers/specs/2026-12-02-local-path-control-design.md, section 9.
"""
from geometry_msgs.msg import Twist
from line_follower_interfaces.msg import LfPose, LinePath

from .split import codec
from .split.common import POSE_QOS, TOPIC_PATH, TOPIC_POSE, fill, pose_payload


class ExternalControlLink:
    def __init__(self, node):
        self.node = node
        self.pose_pub = node.create_publisher(LfPose, TOPIC_POSE, POSE_QOS)
        self.path_pub = node.create_publisher(LinePath, TOPIC_PATH, POSE_QOS)
        node.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)

    def on_cmd(self, msg):
        self.node.v_cmd, self.node.w_cmd = msg.linear.x, msg.angular.z

    def publish_pose(self, stamp):
        if self.node.pose is None:
            return
        out = LfPose()
        out.header.stamp = stamp
        out.header.frame_id = 'odom'
        self.pose_pub.publish(fill(out, pose_payload(self.node)))

    def publish_path(self):
        node = self.node
        out = LinePath()
        out.header.stamp = node.get_clock().now().to_msg()
        out.header.frame_id = 'odom'
        self.path_pub.publish(fill(out, codec.make_path(node.path, node.path_end, node.t_point)))
