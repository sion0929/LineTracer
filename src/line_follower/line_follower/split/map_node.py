"""map_node (split mode): PerceptionFrame -> LineMap -> /lf/map/patch (+ /lf/map for rviz).

Applies each frame with the same LineMap.freeze / update calls follower_node makes and publishes
the window that changed (one patch per frame, empty when nothing changed, so planning replans
once per camera frame as in follower_node). Once a second the whole written extent goes out as a
full patch (full = true) for late joiners; /lf/map is a 4 m x 4 m, 1 cm OccupancyGrid at `grid_hz`
(default 2 Hz).
"""
import array

import rclpy
from line_follower_interfaces.msg import LfPose, LineMapPatch, PerceptionFrame
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from std_msgs.msg import String

from ..node_core import spin
from ..perception.stage import PerceptionStage
from . import codec
from .common import (POSE_QOS, RELIABLE, TOPIC_FRAME, TOPIC_LOCAL_END, TOPIC_LOCAL_PATH, TOPIC_MAP, TOPIC_PATCH,
                     TOPIC_POSE, TOPIC_RAW_PATCH, fill, frame_of, setup)


class MapNode(Node):
    def __init__(self):
        super().__init__('map_node')
        setup(self)
        self.grid_hz = float(self.declare_parameter('grid_hz', 2.0).value)
        self.map = PerceptionStage.make_map(self)
        self.extent = None              # union of every window written so far
        self.pose = None
        self.bad_grid = False
        self.use_pm_node = bool(self.get_parameter('use_path_map_node').value)
        patch_topic = TOPIC_RAW_PATCH if self.use_pm_node else TOPIC_PATCH
        self.patch_pub = self.create_publisher(LineMapPatch, patch_topic, RELIABLE)
        self.grid_pub = self.create_publisher(OccupancyGrid, TOPIC_MAP, 1)
        self.local_every = self.get_parameter('local_endpoint_every').value
        self.n_frames = 0
        if self.local_every > 0:
            self.local_path_pub = self.create_publisher(Path, TOPIC_LOCAL_PATH, 1)
            self.local_end_pub = self.create_publisher(String, TOPIC_LOCAL_END, 1)
        t = self.timing.wrap
        self.create_subscription(PerceptionFrame, TOPIC_FRAME, t('frame', self.on_frame), RELIABLE)
        self.create_subscription(LfPose, TOPIC_POSE, self.on_pose, POSE_QOS)
        self.create_timer(1.0, t('full_patch', self.publish_full))
        self.create_timer(1.0 / max(self.grid_hz, 0.1), t('occupancy', self.publish_grid))
        self.get_logger().info(f"map node started (map_mode={self.get_parameter('map_mode').value})")

    def on_pose(self, msg):
        self.pose = (msg.x, msg.y, msg.yaw)

    def on_frame(self, msg):
        frame = frame_of(msg)
        if not codec.grid_matches(frame):
            if not self.bad_grid:
                self.get_logger().error(
                    f"frame BEV grid {frame['rows']}x{frame['cols']} (x_far {frame['x_far']:.3f}) does not "
                    'match this node (set the same LF_X_FAR on every node): frames dropped')
                self.bad_grid = True
            return
        rect = codec.apply_frame(self.map, frame)
        self.extent = codec.union(self.extent, rect)
        out = LineMapPatch()
        out.header = msg.header
        self.patch_pub.publish(fill(out, codec.make_patch(self.map, rect)))
        if self.local_every > 0 and frame['has_pose']:
            self.n_frames += 1
            if self.n_frames % self.local_every == 0:
                self.publish_local(msg.header, (frame['x'], frame['y'], frame['yaw']))

    def publish_local(self, header, pose):
        """Whole map path ahead of the pose of the frame just applied, and 'kind length'."""
        r = self.map.local_endpoint(*pose)
        path = Path()
        path.header.stamp = header.stamp
        path.header.frame_id = 'odom'
        for x, y in r['points']:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.local_path_pub.publish(path)
        self.local_end_pub.publish(String(data=f"{r['kind']} {r['length']:.2f}"))

    def publish_full(self):
        if self.extent is None:
            return
        out = LineMapPatch()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'odom'
        self.patch_pub.publish(fill(out, codec.make_patch(self.map, self.extent, full=True)))

    def publish_grid(self):
        if self.pose is None or self.grid_pub.get_subscription_count() == 0:
            return
        data, ox, oy, n = codec.occupancy(self.map, self.pose[0], self.pose[1])
        out = OccupancyGrid()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'odom'
        out.info.resolution = 0.01
        out.info.width = out.info.height = n
        out.info.origin.position.x, out.info.origin.position.y = ox, oy
        out.info.origin.orientation.w = 1.0
        # array('b') straight from the int8 buffer: the same int8[] payload as data.ravel().tolist() without
        # building 160 000 Python ints (Jetson: ~30 ms per publish while a recorder subscribes, blocking this node)
        out.data = array.array('b', data.tobytes())
        self.grid_pub.publish(out)


def main():
    rclpy.init()
    spin(MapNode())
