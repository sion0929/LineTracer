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

Failure handling (system part, 2026-12-06; the frames, stamps and QoS are unchanged):
- One camera owner: an exclusive flock on /tmp/lf_csi_camera_<sensor_id>.lock. A second csi_camera
  (two launches at once: 12-04 22:36, 12-05 12:02/12:04/16:39 'Device 0 (of 1) is in use') waits
  for the lock and says who holds it, instead of reopening 37-57 times a second. The kernel drops the
  lock when the holder dies, even on SIGKILL.
- A session that never gave a frame (in use / 'Unknown stream deleted') retries after retry_min_s,
  doubling to retry_max_s; after 5 such sessions one ERROR line says what to check.
- A session that gave frames and then failed (mid-run 'SCF_AutocontrolACSync failed', read blocked
  ~5 s = nvarguscamerasrc acquire-wait) reopens at once, as before.
- acquire_wait_ns > 0 sets nvarguscamerasrc acquire-wait (default 0 = element default 5 s).
  Not tried on the camera yet: off by default.
- Frame gaps longer than stall_warn_s (a reopen included) are counted and reported once per 10 s
  log window, with the longest gap: the line comes with the first frame after an outage.
- SIGINT/SIGTERM set a flag; the loop ends and the capture is released, so nvargus does not
  have to clean up after an 'abnormally terminated' client (52 of 149 sessions on 12-04/05).
  A read blocked in a stall (up to acquire-wait 5 s) delays the exit until it returns; launch's
  SIGTERM is also caught, so a release that hangs ends with launch's SIGKILL (10 s after SIGINT).
- No threads: the signal handler only sets the flag; capture, publish and logging run in the loop.
"""
import errno
import fcntl
import os
import signal
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image


def pipeline(sensor_id=0, width=640, height=480, fps=30, flip_method=0, exposure_ns=0, gain=0.0,
             aelock=False, wbmode=1, acquire_wait_ns=0):
    fixed = ''
    if exposure_ns > 0:
        fixed += f' exposuretimerange="{int(exposure_ns)} {int(exposure_ns)}"'
    if gain > 0:
        fixed += f' gainrange="{gain} {gain}"'
    if aelock:
        fixed += ' aelock=true'
    if acquire_wait_ns > 0:
        fixed += f' acquire-wait={int(acquire_wait_ns)}'
    return (f'nvarguscamerasrc sensor-id={sensor_id} wbmode={int(wbmode)}{fixed} ! '
            f'video/x-raw(memory:NVMM),width=1640,height=1232,framerate={fps}/1 ! '
            f'nvvidconv flip-method={flip_method} ! video/x-raw,width={width},height={height},format=BGRx ! '
            'videoconvert ! video/x-raw,format=BGR ! appsink drop=1 max-buffers=1 sync=false')


LOCK_DIR = '/tmp'
FAIL_HINT_AFTER = 5     # sessions in a row without a frame before the ERROR hint


class CameraLock:
    """Exclusive flock per sensor; released by the kernel when the process ends."""

    def __init__(self, sensor_id, lock_dir=LOCK_DIR):
        self.path = os.path.join(lock_dir, f'lf_csi_camera_{int(sensor_id)}.lock')
        self.fd = None
        self.error = None

    def try_acquire(self):
        """True = we hold the lock (or cannot use one); False = another live process holds it."""
        try:
            fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o666)
        except OSError as e:
            # e.g. a lock file left by another user in sticky /tmp (fs.protected_regular): run unlocked
            # rather than not at all
            self.error = f'{self.path}: {e.strerror}; running without the camera lock'
            return True
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as e:
            os.close(fd)
            if e.errno in (errno.EAGAIN, errno.EACCES, errno.EWOULDBLOCK):
                return False
            self.error = f'{self.path}: flock: {e.strerror}; running without the camera lock'
            return True
        self.fd = fd
        try:
            # the holder's pid, for the other node's message only; /tmp is on '/', which may be full
            # (ENOSPC): the lock is held either way, so a failed write must not stop the camera
            os.ftruncate(fd, 0)
            os.write(fd, f'{os.getpid()}\n'.encode())
        except OSError as e:
            self.error = f'{self.path}: pid not written ({e.strerror}); the lock is held'
        return True

    def holder(self):
        try:
            with open(self.path) as f:
                return f.read().strip() or '?'
        except OSError:
            return '?'

    def release(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


def retry_delay(fails, lo, hi):
    """Back-off after `fails` sessions in a row without a frame (1 -> lo, doubling, capped at hi)."""
    if fails <= 0:
        return 0.0
    return min(hi, lo * (2 ** (fails - 1)))


class CsiCamera(Node):
    def __init__(self):
        super().__init__('csi_camera')
        for name, default in (('sensor_id', 0), ('width', 640), ('height', 480), ('fps', 30),
                              ('flip_method', 0), ('frame_id', 'camera_rgb_frame'),
                              ('exposure_ns', 0), ('gain', 0.0), ('aelock', False), ('wbmode', 1),
                              ('acquire_wait_ns', 0), ('retry_min_s', 0.5), ('retry_max_s', 5.0),
                              ('stall_warn_s', 0.2), ('lock', True)):
            self.declare_parameter(name, default)
        self.pub = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.cap = None
        self.frames = 0
        self.t_log = time.monotonic()
        self.stop = False
        self.lock = CameraLock(self.get_parameter('sensor_id').value) if self.get_parameter('lock').value else None
        self.locked = self.lock is None
        self.lock_warned = False
        self.session_frames = 0     # frames from the current capture session
        self.fails = 0              # sessions in a row that gave no frame
        self.hinted = False
        self.t_frame = None         # monotonic time of the last frame
        self.gaps = 0               # frame gaps > stall_warn_s in this log window
        self.gap_max = 0.0
        self.reopens = 0

    def open(self):
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        desc = pipeline(gp('sensor_id'), gp('width'), gp('height'), gp('fps'), gp('flip_method'),
                        gp('exposure_ns'), gp('gain'), gp('aelock'), gp('wbmode'), gp('acquire_wait_ns'))
        cap = cv2.VideoCapture(desc, cv2.CAP_GSTREAMER)
        if not cap.isOpened():
            self.get_logger().error(f'camera did not open (is it connected? sensor-id {gp("sensor_id")}): {desc}')
            return None
        self.get_logger().info(f'camera open: {desc}')
        return cap

    def _sleep(self, seconds):
        t_end = time.monotonic() + seconds
        while not self.stop and time.monotonic() < t_end:
            time.sleep(min(0.1, max(0.0, t_end - time.monotonic())))

    def _session_failed(self):
        """A capture session ended: back off only if it never gave a frame."""
        if self.session_frames > 0:
            self.fails = 0
            return
        self.fails += 1
        if self.fails >= FAIL_HINT_AFTER and not self.hinted:
            self.hinted = True
            self.get_logger().error(
                f'camera gave no frame in {self.fails} sessions in a row. Check: another camera user '
                "(pgrep -af 'csi_camera|gst-launch|nvarguscamerasrc'); nvargus-daemon state "
                '(systemctl status nvargus-daemon); if nothing else holds it: sudo systemctl restart '
                'nvargus-daemon, then one test grab (12-05 11:24 case). Retrying every '
                f"{self.get_parameter('retry_max_s').value:.0f} s at most.")
        self._sleep(retry_delay(self.fails, self.get_parameter('retry_min_s').value,
                                self.get_parameter('retry_max_s').value))

    def spin_once(self):
        if not self.locked:
            if self.lock.try_acquire():
                self.locked = True
                if self.lock.error:
                    self.get_logger().warning(self.lock.error)
                if self.lock_warned:
                    self.get_logger().info('camera lock acquired')
            else:
                if not self.lock_warned:
                    self.lock_warned = True
                    self.get_logger().error(
                        f'another csi_camera (pid {self.lock.holder()}) holds {self.lock.path}: '
                        'is a second launch running? waiting for it to exit')
                self._sleep(2.0)
                return
        if self.cap is None:
            self.cap = self.open()
            self.session_frames = 0
            if self.cap is None:
                self._session_failed()
                return
        ok, frame = self.cap.read()
        if not ok:
            if self.stop:
                return
            self.get_logger().warning('camera read failed, reopening')
            self.cap.release()
            self.cap = None
            self.reopens += 1
            # t_frame is kept: the first frame after the reopen counts the whole outage as one gap
            self._session_failed()
            return
        self.session_frames += 1
        self.fails = 0
        now = time.monotonic()
        if self.t_frame is not None:
            gap = now - self.t_frame
            if gap > self.get_parameter('stall_warn_s').value:
                self.gaps += 1
                self.gap_max = max(self.gap_max, gap)
        self.t_frame = now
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
            if self.gaps or self.reopens:
                self.get_logger().warning(
                    f'frame gaps > {self.get_parameter("stall_warn_s").value * 1000:.0f} ms: {self.gaps} '
                    f'(max {self.gap_max * 1000:.0f} ms), reopens {self.reopens} in the last {now - self.t_log:.0f} s')
            self.frames, self.t_log = 0, now
            self.gaps, self.gap_max, self.reopens = 0, 0.0, 0

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        if self.lock is not None:
            self.lock.release()


def main():
    # our own SIGINT/SIGTERM handlers: a second Ctrl-C (terminal + launch both send one) must not kill
    # the process before the capture is released
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CsiCamera()

    def on_signal(signum, frame):  # noqa: ARG001
        node.stop = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        while rclpy.ok() and not node.stop:
            node.spin_once()
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
