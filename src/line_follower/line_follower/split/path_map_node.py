"""path_map_node (split mode): raw map patches -> refined path map patches (+ /lf/path_map).

The map node keeps only the raw grid; this node cleans and gap-bridges it (path_map.py) and sends
the refined map to planning as /lf/map/patch.  /lf/path_map is a 4 m x 4 m, 1 cm OccupancyGrid of the
refined map at 2 Hz (same format as /lf/map in map_node).
"""
import rclpy
from line_follower_interfaces.msg import LfPose, LineMapPatch
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node

from ..node_core import spin
from ..perception.stage import PerceptionStage
from . import codec
from .common import (POSE_QOS, RELIABLE, TOPIC_PATH_OCC, TOPIC_PATCH, TOPIC_POSE, TOPIC_RAW_PATCH,
                     fill, patch_of, setup)


class PathMapNode(Node):
    def __init__(self):
        super().__init__('path_map_node')
        setup(self)
        self.map = PerceptionStage.make_map(self)
        self.extent = None              # union of every window written so far
        self.pose = None
        self.patch_pub = self.create_publisher(LineMapPatch, TOPIC_PATCH, RELIABLE)
        self.grid_pub = self.create_publisher(OccupancyGrid, TOPIC_PATH_OCC, 1)
        t = self.timing.wrap
        self.create_subscription(LineMapPatch, TOPIC_RAW_PATCH, t('raw_patch', self.on_raw_patch), RELIABLE)
        self.create_subscription(LfPose, TOPIC_POSE, self.on_pose, POSE_QOS)
        self.create_timer(1.0, t('full_patch', self.publish_full))
        self.create_timer(0.5, t('occupancy', self.publish_grid))
        self.get_logger().info('path map node started')

    def on_pose(self, msg):
        self.pose = (msg.x, msg.y, msg.yaw)

    def on_raw_patch(self, msg):
        patch = patch_of(msg)
        upd = codec.paste_patch(self.map, patch)
        self.extent = codec.union(self.extent, upd)
        target = self.extent if msg.full else upd
        out = LineMapPatch()
        out.header = msg.header
        self.patch_pub.publish(fill(out, codec.make_refined_patch(self.map, target, full=bool(msg.full))))

    def publish_full(self):
        if self.extent is None:
            return
        out = LineMapPatch()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'odom'
        self.patch_pub.publish(fill(out, codec.make_refined_patch(self.map, self.extent, full=True)))

    def publish_grid(self):
        if self.pose is None or self.grid_pub.get_subscription_count() == 0:
            return
        data, ox, oy, n = codec.occupancy(self.map, self.pose[0], self.pose[1], layer=self.map.path)
        out = OccupancyGrid()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'odom'
        out.info.resolution = 0.01
        out.info.width = out.info.height = n
        out.info.origin.position.x, out.info.origin.position.y = ox, oy
        out.info.origin.orientation.w = 1.0
        out.data = data.ravel().tolist()
        self.grid_pub.publish(out)


def main():
    rclpy.init()
    spin(PathMapNode())
