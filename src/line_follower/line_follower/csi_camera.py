"""CSI camera (IMX219 on the Jetson) -> /camera/image_raw, 640x480 bgr8 at 30 Hz.

The sensor runs in its 1640x1232 mode (2x2 binning, full 4:3 field of view, 30 fps) and the Jetson
ISP scales it to 640x480, so the field of view matches vision.py and no CPU time is spent on
resizing. The lecture's camera wrapper opens the 3264x2464 mode (max ~21 fps) and is set up for a
stereo camera, so we use this small node instead (docs/REAL_ROBOT_SETUP.md 2-4).

    ros2 run line_follower csi_camera [--ros-args -p sensor_id:=0 -p flip_method:=0]

Stamps are the time the frame left the driver (OpenCV's appsink gives no wall-clock capture time:
CAP_PROP_POS_MSEC is pipeline running time); perception subtracts `image_delay`, measured on the
first day, to get the capture time (docs/REAL_ROBOT_TEST.md, camera latency). Exposure / gain /
white balance can be fixed with the exposure_ns, gain, aelock and wbmode parameters.
"""
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def pipeline(sensor_id=0, width=640, height=480, fps=30, flip_method=0, exposure_ns=0, gain=0.0,
             aelock=False, wbmode=1):
    fixed = ''
    if exposure_ns > 0:
        fixed += f' exposuretimerange="{int(exposure_ns)} {int(exposure_ns)}"'
    if gain > 0:
        fixed += f' gainrange="{gain} {gain}"'
    if aelock:
        fixed += ' aelock=true'
    return (f'nvarguscamerasrc sensor-id={sensor_id} wbmode={int(wbmode)}{fixed} ! '
            f'video/x-raw(memory:NVMM),width=1640,height=1232,framerate={fps}/1 ! '
            f'nvvidconv flip-method={flip_method} ! video/x-raw,width={width},height={height},format=BGRx ! '
            'videoconvert ! video/x-raw,format=BGR ! appsink drop=1 max-buffers=1 sync=false')


class CsiCamera(Node):
    def __init__(self):
        super().__init__('csi_camera')
        for name, default in (('sensor_id', 0), ('width', 640), ('height', 480), ('fps', 30),
                              ('flip_method', 0), ('frame_id', 'camera_rgb_frame'),
                              ('exposure_ns', 0), ('gain', 0.0), ('aelock', False), ('wbmode', 1)):
            self.declare_parameter(name, default)
        self.pub = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.cap = None
        self.frames = 0
        self.t_log = time.monotonic()

    def open(self):
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        desc = pipeline(gp('sensor_id'), gp('width'), gp('height'), gp('fps'), gp('flip_method'),
                        gp('exposure_ns'), gp('gain'), gp('aelock'), gp('wbmode'))
        cap = cv2.VideoCapture(desc, cv2.CAP_GSTREAMER)
        if not cap.isOpened():
            self.get_logger().error(f'camera did not open (is it connected? sensor-id {gp("sensor_id")}): {desc}')
            return None
        self.get_logger().info(f'camera open: {desc}')
        return cap

    def spin_once(self):
        if self.cap is None:
            self.cap = self.open()
            if self.cap is None:
                time.sleep(2.0)
                return
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warning('camera read failed, reopening')
            self.cap.release()
            self.cap = None
            return
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('frame_id').value
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = frame.tobytes()
        self.pub.publish(msg)
        self.frames += 1
        now = time.monotonic()
        if now - self.t_log >= 10.0:
            self.get_logger().info(f'{self.frames / (now - self.t_log):.1f} Hz')
            self.frames, self.t_log = 0, now


def main():
    rclpy.init()
    node = CsiCamera()
    try:
        while rclpy.ok():
            node.spin_once()
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap is not None:
            node.cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
