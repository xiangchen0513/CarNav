"""Independent latest-frame previews; no synchronized reads, GUI or SDK access."""

from dataclasses import dataclass
import threading
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image

from camera_config.loader import load_config


@dataclass(frozen=True)
class PreviewFrame:
    rgb: np.ndarray
    received: float
    revision: int


def thumbnail(message, kind, bridge, size, depth_max_mm):
    if message.width <= 0 or message.height <= 0:
        raise ValueError('empty image')
    ratio = min(size[0] / message.width, size[1] / message.height, 1.0)
    output_size = (max(1, int(message.width * ratio)), max(1, int(message.height * ratio)))
    if kind == 'color':
        array = bridge.imgmsg_to_cv2(message, desired_encoding='rgb8')
        return np.ascontiguousarray(cv2.resize(array, output_size, interpolation=cv2.INTER_AREA))
    if message.encoding != '16UC1':
        raise ValueError(f'expected 16UC1 depth in mm, got {message.encoding}')
    depth = bridge.imgmsg_to_cv2(message, desired_encoding='passthrough')
    if depth.dtype != np.uint16:
        raise ValueError('expected uint16 depth')
    depth = cv2.resize(depth, output_size, interpolation=cv2.INTER_NEAREST)
    scaled = np.clip(depth.astype(np.float32) * 255 / depth_max_mm, 0, 255).astype(np.uint8)
    colored = cv2.applyColorMap(scaled, cv2.COLORMAP_JET)
    colored[depth == 0] = 0
    return cv2.cvtColor(colored, cv2.COLOR_BGR2RGB)


class PreviewBuffer:
    """Single decoder worker and GUI reader share only short locked snapshots."""

    def __init__(self, settings, clock=time.monotonic):
        self.settings, self.clock = settings, clock
        self.lock = threading.Lock()
        self.enabled = True
        self.size = (settings['max_width'], settings['max_height'])
        self.generation = 0
        self.sequence = 0
        self.messages = {}
        self.processed = {}
        self.frames = {}
        self.errors = {}
        self.worker_error = None

    def receive(self, kind, message, ros_now):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        timeout = self.settings['stale_timeout_sec']
        # RealSense stamps are ROS time, not monotonic time. Reject delayed
        # stamped frames before a fresh arrival timestamp could disguise them.
        stale = stamp > 0 and ros_now > 0 and not -.2 <= ros_now - stamp <= timeout
        with self.lock:
            if not self.enabled:
                return
            self.sequence += 1
            self.messages[kind] = (message, self.clock(), self.sequence)
            if stale:
                self.messages.pop(kind, None)
                self.frames.pop(kind, None)
                self.errors[kind] = '图像时间戳过期 / 不匹配'

    def set_enabled(self, enabled):
        with self.lock:
            self.enabled = bool(enabled)
            self.generation += 1
            self.messages.clear()
            self.frames.clear()
            self.errors.clear()

    def set_size(self, width, height):
        size = (max(1, min(int(width), self.settings['max_width'])),
                max(1, min(int(height), self.settings['max_height'])))
        with self.lock:
            if size != self.size:
                self.size = size
                self.generation += 1

    def process(self, bridge):
        with self.lock:
            if not self.enabled:
                return
            pending, generation, size = dict(self.messages), self.generation, self.size
        for kind, (message, received, sequence) in pending.items():
            key = (sequence, generation)
            if self.processed.get(kind) == key:
                continue
            frame, error = None, None
            try:
                if self.clock() - received > self.settings['stale_timeout_sec']:
                    error = '图像超时'
                else:
                    pixels = thumbnail(message, kind, bridge, size, self.settings['depth_max_mm'])
                    frame = PreviewFrame(pixels, received, sequence * 1000000 + generation)
            except Exception as exc:
                error = f'解码失败：{exc}'
            with self.lock:
                if self.enabled and self.generation == generation and self.messages.get(kind, (None, None, None))[2] == sequence:
                    self.processed[kind] = key
                    self.frames[kind] = frame
                    self.errors[kind] = error

    def snapshot(self):
        now = self.clock()
        results = {}
        with self.lock:
            for kind in ('color', 'depth'):
                frame = self.frames.get(kind)
                reason = self.worker_error or self.errors.get(kind)
                if not self.enabled:
                    reason = '预览已暂停'
                elif frame is not None and now-frame.received > self.settings['stale_timeout_sec']:
                    reason = '图像超时'
                if reason:
                    results[kind] = (None, reason)
                elif frame is None:
                    results[kind] = (None, '等待图像')
                else:
                    results[kind] = (frame, '')
        return results


class PreviewStream:
    """Caller owns rclpy.init/shutdown. No waiting for a camera at construction."""

    def __init__(self, config_file=None):
        self.config = load_config(config_file)
        self.settings = self.config['preview']
        self.buffer = PreviewBuffer(self.settings)
        self._stop = threading.Event()
        self._node = Node('teleop_camera_preview')
        self._executor = SingleThreadedExecutor(context=self._node.context)
        self._thread = None
        try:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            for kind in ('color', 'depth'):
                self._node.create_subscription(
                    Image, self.config['ros'][kind + '_topic'],
                    lambda msg, name=kind: self.buffer.receive(
                        name, msg, self._node.get_clock().now().nanoseconds * 1e-9), qos)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._spin, name='camera-preview-rx', daemon=False)
            self._thread.start()
        except BaseException:
            self._executor.shutdown()
            self._node.destroy_node()
            raise

    def _spin(self):
        next_frame = 0.0
        try:
            bridge = CvBridge()
            while not self._stop.is_set() and self._node.context.ok():
                self._executor.spin_once(timeout_sec=.01)
                now = time.monotonic()
                if now >= next_frame:
                    self.buffer.process(bridge)
                    next_frame = time.monotonic() + 1 / self.settings['fps']
        except Exception as exc:
            if not self._stop.is_set():
                with self.buffer.lock:
                    self.buffer.worker_error = f'预览接收失败：{exc}'

    def set_enabled(self, enabled):
        self.buffer.set_enabled(enabled)

    def set_size(self, width, height):
        self.buffer.set_size(width, height)

    def snapshot(self):
        return self.buffer.snapshot()

    def close(self):
        if self._stop.is_set():
            return
        self._stop.set()
        self._executor.wake()
        self._thread.join()
        self._executor.remove_node(self._node)
        self._executor.shutdown()
        self._node.destroy_node()
