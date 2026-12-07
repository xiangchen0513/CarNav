from __future__ import annotations

import os
import argparse
import time
from pathlib import Path
from threading import Lock, Thread, current_thread

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

try:
    import pyrealsense2 as rs
except ImportError:  # pragma: no cover - handled at runtime
    rs = None


def _default_camera_config_file() -> str:
    return str(
        Path(get_package_share_directory('mission'), 'config', 'camera_config.yaml')
    )


def _load_camera_config(camera_config_file: str) -> tuple[np.ndarray, np.ndarray]:
    config_path = Path(camera_config_file).expanduser()
    if not config_path.is_file():
        raise FileNotFoundError(f'camera config file not found: {config_path}')

    with config_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    camera = data.get('camera', {})

    intrinsics = np.asarray(camera.get('intrinsics'), dtype=np.float64)
    if intrinsics.shape != (3, 3):
        raise ValueError(f'invalid intrinsics shape: {intrinsics.shape}')

    dist_coeffs = camera.get('dist_coeffs')
    if dist_coeffs is None:
        dist_coeffs = np.zeros((1, 5), dtype=np.float64)
    else:
        dist_coeffs = np.asarray(dist_coeffs, dtype=np.float64)
    dist_coeffs = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)

    return intrinsics, dist_coeffs


class Realsense2Part:
    def __init__(
        self,
        id: int = 0,
        rgb_width: int = 640,
        rgb_height: int = 480,
        rgb_fps: int = 15,
        is_depth: bool = True,
        is_depth_pix: bool = False,
        is_colormap: bool = True,
        is_filter: bool = True,
        is_fps: bool = True,
        camera_config_file: str | None = None,
    ) -> None:
        """Threaded RealSense RGB-D capture helper."""
        if rs is None:
            raise RuntimeError(
                'pyrealsense2 is not installed, cannot start RealSense capture'
            )

        self.id_camera = id
        self.im_width = rgb_width
        self.im_height = rgb_height
        self.im_fps = rgb_fps
        self.is_depth = is_depth
        self.is_depth_pix = is_depth_pix
        self.is_colormap = is_colormap
        self.is_filter = is_filter
        self.is_fps = is_fps

        self.depth_fps = self.im_fps
        self.align = None
        self.config = None
        self.pipeline = None
        self.start_time = time.time()
        self.frame_count = 0
        self.aligned_color_frame = None
        self.aligned_depth_frame = None
        self.connected = False
        self.lock = Lock()
        self.camera_Intrinsics = None
        self.distCoeffs = None
        self.rgb_image = None
        self.depth_image = None
        self.rgbd_image = None
        self.frame_id = -1
        self.stop_thread = False
        self._capture_thread: Thread | None = None

        self.camera_config_file = camera_config_file or _default_camera_config_file()
        self._load_camera_parameters()
        self.camera_config()
        self.start_camera()

    def _load_camera_parameters(self) -> None:
        self.camera_Intrinsics, self.distCoeffs = _load_camera_config(
            self.camera_config_file
        )

    def camera_config(self) -> None:
        self.align = rs.align(rs.stream.color)
        self.config = rs.config()
        self.config.enable_stream(
            rs.stream.color, self.im_width, self.im_height, rs.format.bgr8, self.im_fps
        )
        self.config.enable_stream(
            rs.stream.depth, self.im_width, self.im_height, rs.format.z16, self.depth_fps
        )

        connect_device = []
        for d in rs.context().devices:
            name = d.get_info(rs.camera_info.name)
            serial = d.get_info(rs.camera_info.serial_number)
            print('Found device:', name, serial)
            if name.lower() != 'platform camera':
                connect_device.append(serial)

        if self.id_camera >= len(connect_device):
            raise RuntimeError('Camera device not detected')

        self.config.enable_device(connect_device[self.id_camera])
        self.pipeline = rs.pipeline()
        self.pipeline.start(self.config)
        self.connected = True
        time.sleep(1.0)

    def start_camera(self) -> None:
        if self._capture_thread is not None and self._capture_thread.is_alive():
            return
        self.stop_thread = False
        self._capture_thread = Thread(target=self.get_data, daemon=True)
        self._capture_thread.start()

    def stop_camera(self) -> None:
        self.stop_thread = True
        if self.pipeline is not None and self.connected:
            try:
                self.pipeline.stop()
            finally:
                self.connected = False

        if self._capture_thread is not None and self._capture_thread.is_alive():
            if self._capture_thread is not current_thread():
                self._capture_thread.join(timeout=1.0)
        self._capture_thread = None

    def close(self) -> None:
        """Release the camera and stop the background capture thread."""
        self.stop_camera()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def return_data(self):
        self.lock.acquire()
        try:
            return self.rgb_image, self.depth_image, self.frame_id
        finally:
            self.lock.release()

    def pixel2point(self, xy):
        dis = self.aligned_depth_frame.get_distance(xy[0], xy[1])
        return rs.rs2_deproject_pixel_to_point(self.intrinsics, xy, dis)

    def get_data(self) -> None:
        while True:
            if self.stop_thread:
                break

            try:
                frames = self.pipeline.wait_for_frames()
                self.frame_id = frames.get_frame_number()
                aligned_frames = self.align.process(frames)
                aligned_color_frame = aligned_frames.get_color_frame()
                aligned_depth_frame = aligned_frames.get_depth_frame()
                self.aligned_color_frame = aligned_color_frame
                self.aligned_depth_frame = aligned_depth_frame

                self.lock.acquire()
                try:
                    self.intrinsics = self.camera_Intrinsics
                    self.depth_image = np.asanyarray(aligned_depth_frame.get_data())
                    self.rgb_image = np.asanyarray(aligned_color_frame.get_data())

                    if self.is_depth and self.is_colormap:
                        self.rgbd_image = cv2.applyColorMap(
                            cv2.convertScaleAbs(self.depth_image, alpha=0.1),
                            cv2.COLORMAP_JET,
                        )
                finally:
                    self.lock.release()

            except Exception:
                time.sleep(0.05)
                continue

            time.sleep(0.02)


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Run RealSense RGB-D capture preview.',
        allow_abbrev=False,
    )
    parser.add_argument('--id', type=int, default=0, help='camera device index')
    parser.add_argument('--width', type=int, default=640, help='RGB width')
    parser.add_argument('--height', type=int, default=480, help='RGB height')
    parser.add_argument('--fps', type=int, default=15, help='RGB FPS')
    parser.add_argument(
        '--camera-config-file',
        default=None,
        help='camera_config.yaml path',
    )
    parser.add_argument(
        '--no-depth',
        action='store_true',
        help='do not display depth preview',
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)

    if not os.environ.get('DISPLAY'):
        raise RuntimeError(
            'No DISPLAY environment variable found. '
            'Run this on a local desktop session or use ssh -X / ssh -Y '
            'with X11 forwarding enabled.'
        )

    camera = Realsense2Part(
        id=args.id,
        rgb_width=args.width,
        rgb_height=args.height,
        rgb_fps=args.fps,
        is_depth=not args.no_depth,
        is_depth_pix=False,
        is_colormap=True,
        is_filter=True,
        is_fps=True,
        camera_config_file=args.camera_config_file,
    )

    try:
        cv2.namedWindow('RealSense RGB', cv2.WINDOW_NORMAL)
        if not args.no_depth:
            cv2.namedWindow('RealSense Depth', cv2.WINDOW_NORMAL)

        while True:
            rgb_image, depth_image, frame_id = camera.return_data()
            if rgb_image is None:
                time.sleep(0.05)
                continue

            cv2.imshow('RealSense RGB', rgb_image)
            if not args.no_depth and depth_image is not None:
                depth_vis = cv2.applyColorMap(
                    cv2.convertScaleAbs(depth_image, alpha=0.1),
                    cv2.COLORMAP_JET,
                )
                cv2.imshow('RealSense Depth', depth_vis)

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord('q')):
                break
    finally:
        camera.close()
        cv2.destroyAllWindows()

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
