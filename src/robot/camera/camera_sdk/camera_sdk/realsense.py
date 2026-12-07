import threading
import time

import numpy as np

from camera_config.frame import RGBDFrame
from camera_config.loader import load_config


class SDKCamera:
    """Direct SDK capture; no ROS imports or ROS node required."""

    def __init__(self, config_file=None):
        import pyrealsense2 as rs

        self.config = load_config(config_file)
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._frame = None
        self._error = None
        self._closed = False
        self._rs = rs
        self._pipeline = rs.pipeline()
        stream = self.config['stream']
        config = rs.config()
        config.enable_stream(rs.stream.color, stream['width'], stream['height'],
                             rs.format.bgr8, stream['fps'])
        config.enable_stream(rs.stream.depth, stream['width'], stream['height'],
                             rs.format.z16, stream['fps'])
        self._align = rs.align(rs.stream.color)
        # start() fails rather than attempting to reset a device owned by ROS.
        profile = self._pipeline.start(config)
        try:
            self._depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
            self._thread = threading.Thread(target=self._capture, daemon=True)
            self._thread.start()
        except Exception:
            self._pipeline.stop()
            raise

    def _capture(self):
        sequence = 0
        timeout_ms = max(1, int(self.config['capture']['timeout_sec'] * 1000))
        while not self._stop.is_set():
            try:
                frames = self._align.process(self._pipeline.wait_for_frames(timeout_ms))
                color, depth = frames.get_color_frame(), frames.get_depth_frame()
                if not color or not depth:
                    continue
                rgb = np.asanyarray(color.get_data()).copy()
                raw = np.asanyarray(depth.get_data())
                # Z16 units are device-dependent. Expose mm like the ROS driver.
                dep = (raw.copy() if abs(self._depth_scale - 0.001) < 1e-9
                       else raw.astype(np.float32) * (self._depth_scale * 1000.0))
                expected = (self.config['stream']['height'], self.config['stream']['width'])
                if rgb.shape[:2] != expected or dep.shape != expected:
                    raise ValueError(f'RGB-D dimensions must match configured {expected}')
                sequence += 1
                frame = RGBDFrame(rgb, dep, sequence, color.get_timestamp() / 1000.0,
                                  str(color.get_frame_timestamp_domain()), time.monotonic())
                with self._lock:
                    self._frame = frame
                self._ready.set()
            except Exception as exc:
                if not self._stop.is_set():
                    with self._lock:
                        self._error = exc
                    self._ready.set()
                break

    def read(self, timeout_sec=None):
        timeout = self.config['capture']['timeout_sec'] if timeout_sec is None else timeout_sec
        if not self._ready.wait(timeout):
            raise TimeoutError('No RGB-D frames from SDK; check USB and device ownership')
        with self._lock:
            if self._closed:
                raise RuntimeError('SDK camera is closed')
            if self._error is not None:
                raise RuntimeError(f'SDK capture failed: {self._error}') from self._error
            frame = self._frame
        if frame is None or time.monotonic() - frame.received_monotonic > timeout:
            raise TimeoutError('No fresh RGB-D frames from SDK')
        return frame

    def return_data(self):
        frame = self.read()
        return frame.color, frame.depth_mm, frame.sequence

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        self._ready.set()
        try:
            self._pipeline.stop()
        finally:
            self._thread.join()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
