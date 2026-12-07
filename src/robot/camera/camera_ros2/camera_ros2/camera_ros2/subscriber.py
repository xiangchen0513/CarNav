import threading
import time

import message_filters
import numpy as np
from cv_bridge import CvBridge
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image

from camera_config.frame import RGBDFrame
from camera_config.loader import load_config


class ROSCamera:
    """Latest synchronized pair. The caller owns rclpy.init/shutdown."""

    def __init__(self, config_file=None):
        self.config = load_config(config_file)
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._frame = None
        self._error = None
        self._closed = False
        self._sequence = 0
        self._bridge = CvBridge()
        self._node = Node('camera_rgbd_subscriber')
        self._executor = SingleThreadedExecutor()
        settings = self.config['ros']
        qos = QoSProfile(depth=settings['qos_depth'],
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST)
        try:
            self._color_sub = message_filters.Subscriber(
                self._node, Image, settings['color_topic'], qos_profile=qos)
            self._depth_sub = message_filters.Subscriber(
                self._node, Image, settings['depth_topic'], qos_profile=qos)
            self._sync = message_filters.ApproximateTimeSynchronizer(
                [self._color_sub, self._depth_sub],
                queue_size=settings['sync_queue_size'], slop=settings['sync_slop_sec'])
            self._sync.registerCallback(self._on_frames)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception:
            self._executor.shutdown()
            self._node.destroy_node()
            raise

    def _spin(self):
        try:
            self._executor.spin()
        except Exception as exc:
            if not self._closed:
                self._set_error(exc)

    def _set_error(self, exc):
        with self._lock:
            self._error = exc
        self._ready.set()

    def _on_frames(self, color, depth):
        try:
            shape = (self.config['stream']['width'], self.config['stream']['height'])
            if (color.width, color.height) != shape or (depth.width, depth.height) != shape:
                raise ValueError(f'RGB-D dimensions must match configured {shape}')
            if depth.encoding != '16UC1':
                raise ValueError(f'expected 16UC1 depth in mm, got {depth.encoding}')
            rgb = self._bridge.imgmsg_to_cv2(color, desired_encoding='bgr8')
            dep = self._bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
            if dep.dtype != np.uint16:
                raise ValueError('expected uint16 depth')
            stamp = color.header.stamp.sec + color.header.stamp.nanosec * 1e-9
            with self._lock:
                # Sequence is local so device restarts may reset their timestamps.
                self._sequence += 1
                self._frame = RGBDFrame(rgb.copy(), dep.copy(), self._sequence,
                                        stamp, 'ros_header', time.monotonic())
            self._ready.set()
        except Exception as exc:
            self._set_error(exc)

    def read(self, timeout_sec=None):
        timeout = self.config['capture']['timeout_sec'] if timeout_sec is None else timeout_sec
        if not self._ready.wait(timeout):
            raise TimeoutError('No synchronized RGB-D pair; check camera driver and configured topics')
        with self._lock:
            if self._closed:
                raise RuntimeError('camera subscriber is closed')
            if self._error is not None:
                raise RuntimeError(f'camera subscription failed: {self._error}') from self._error
            frame = self._frame
        if frame is None or time.monotonic() - frame.received_monotonic > timeout:
            raise TimeoutError('No fresh RGB-D pair received')
        return frame

    def return_data(self):
        frame = self.read()
        return frame.color, frame.depth_mm, frame.sequence

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._ready.set()
        self._executor.shutdown()
        self._thread.join()
        self._node.destroy_node()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
