from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .getRealsense import Realsense2Part
from .trans_utils import get_depth_at_bbox_center

try:
    import cv2.aruco as aruco
except ImportError:  # pragma: no cover - handled at runtime
    aruco = None


def _default_camera_config_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'camera_config.yaml',
    )


def _default_output_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'qr_slot_map_runtime.yaml',
    )


def _load_camera_intrinsics(camera_config_file: str) -> np.ndarray:
    config_path = Path(camera_config_file).expanduser()
    if not config_path.is_file():
        raise FileNotFoundError(f'camera config file not found: {config_path}')

    with config_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    camera = data.get('camera', {})
    intrinsics = np.asarray(camera.get('intrinsics'), dtype=float)
    if intrinsics.shape != (3, 3):
        raise ValueError(f'invalid intrinsics shape: {intrinsics.shape}')

    return intrinsics.astype(np.float64)


def _marker_text(marker_id: int) -> str:
    return f'aruco_{int(marker_id)}'


def _workspace_root() -> Path:
    """尽量定位到仓库根目录，方便落盘调试图片。"""
    current = Path(__file__).resolve()
    for parent in current.parents:
        if (parent / 'src' / 'tasks' / 'mission' / 'package.xml').is_file():
            return parent
    return Path.cwd()


_DEFAULT_MARKER_CLASS_MAP: dict[int, str] = {
    1: 'item_a',
    2: 'item_b',
    3: 'item_c',
    4: 'item_d',
}


class ArucoQrManagerNode(Node):
    def __init__(
        self,
        camera_config_file: str | None = None,
        output_file: str | None = None,
        scan_timeout_sec: float = 3.0,
        max_attempts: int = 20,
        show_window: bool = False,
    ) -> None:
        super().__init__('qr_manager_node')

        if aruco is None:
            raise RuntimeError('opencv-contrib-python is required for ArUco detection')
        if cv2 is None:
            raise RuntimeError('opencv-python is not installed, cannot start QR manager')

        self.camera_config_file = camera_config_file or _default_camera_config_file()
        self.cam_intrinsics = _load_camera_intrinsics(self.camera_config_file)
        self.output_file = output_file or ''
        self.scan_timeout_sec = float(scan_timeout_sec)
        self.max_attempts = int(max_attempts)
        self.show_window = bool(show_window)
        if self.show_window and not os.environ.get('DISPLAY'):
            raise RuntimeError(
                'show_window is enabled but DISPLAY is not set. '
                'Use ssh -X / ssh -Y or run on a desktop session.'
            )

        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_50)
        self.parameters = aruco.DetectorParameters()
        self.marker_class_map = dict(_DEFAULT_MARKER_CLASS_MAP)

        self.slot_info: dict[str, str] = {}
        self.class_to_slot: dict[str, str] = {}
        self.last_result: dict | None = None

        self.qr_trigger_sub = self.create_subscription(String, '/qr_trigger', self.on_trigger_received, 10)
        self.qr_state_pub = self.create_publisher(String, '/qr_task_state', 10)
        self.qr_result_pub = self.create_publisher(String, '/qr_result', 10)
        self.run_service = self.create_service(Trigger, '/run_qr_detection', self.handle_run_service)

        self.get_logger().info('QR manager ready')

    def _failure_snapshot_dir(self) -> Path:
        return _workspace_root() / 'qr_scan_failures'

    def _save_failure_snapshot(
        self,
        rgb_image: np.ndarray | None,
        depth_image: np.ndarray | None,
        slot_name: str | None,
        reason: str,
        frame_id: int | None,
    ) -> None:
        if rgb_image is None:
            self.get_logger().warning(
                f'Unable to save QR failure snapshot for slot={slot_name}: no RGB frame available'
            )
            return

        snapshot_dir = self._failure_snapshot_dir()
        snapshot_dir.mkdir(parents=True, exist_ok=True)
        timestamp = time.strftime('%Y%m%d_%H%M%S', time.localtime())
        slot_tag = str(slot_name) if slot_name else 'unknown'
        frame_tag = f'_frame{int(frame_id)}' if frame_id is not None else ''
        base_name = f'{timestamp}_{slot_tag}{frame_tag}'
        image_path = snapshot_dir / f'{base_name}.png'
        note_path = snapshot_dir / f'{base_name}.txt'

        vis = rgb_image.copy()
        overlay_lines = [
            f'slot: {slot_name}',
            f'frame: {frame_id}',
            f'reason: {reason}',
        ]
        if depth_image is not None:
            overlay_lines.append(f'depth_shape: {tuple(depth_image.shape)}')
        y = 30
        for line in overlay_lines:
            cv2.putText(
                vis,
                line,
                (20, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2,
            )
            y += 30

        ok = cv2.imwrite(str(image_path), vis)
        if not ok:
            self.get_logger().warning(f'Failed to write QR failure snapshot image: {image_path}')
            return

        note_path.write_text(
            '\n'.join(
                [
                    f'slot={slot_name}',
                    f'frame_id={frame_id}',
                    f'reason={reason}',
                    f'image={image_path}',
                ]
            )
            + '\n',
            encoding='utf-8',
        )
        self.get_logger().warning(f'Saved QR failure snapshot to {image_path}')

    def _open_camera(self) -> Realsense2Part:
        self.get_logger().info('Opening RealSense camera for QR scan')
        return Realsense2Part(
            is_colormap=False,
            is_filter=False,
            is_fps=False,
        )

    def _detect_best_marker(self, rgb_image: np.ndarray, depth_image: np.ndarray, frame_id: int) -> dict:
        gray = cv2.cvtColor(rgb_image, cv2.COLOR_BGR2GRAY)
        marker_corners, marker_ids, _ = aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.parameters,
        )
        if marker_ids is None or len(marker_ids) == 0:
            raise RuntimeError('No ArUco marker detected')

        candidates: list[dict] = []
        for i in range(len(marker_ids)):
            marker_id = int(marker_ids[i][0])
            corners = marker_corners[i][0].astype(float)
            x1 = int(np.min(corners[:, 0]))
            y1 = int(np.min(corners[:, 1]))
            x2 = int(np.max(corners[:, 0]))
            y2 = int(np.max(corners[:, 1]))
            bbox = [x1, y1, x2, y2]
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)
            depth_m = get_depth_at_bbox_center(depth_image, bbox)
            if depth_m <= 0.0:
                continue

            area = float(abs(cv2.contourArea(corners.reshape(-1, 1, 2).astype(np.float32))))
            candidates.append(
                {
                    'marker_id': marker_id,
                    'qr_text': _marker_text(marker_id),
                    'parsed_class': self.marker_class_map.get(marker_id, _marker_text(marker_id)),
                    'confidence': 1.0,
                    'bbox': bbox,
                    'center_px': [cx, cy],
                    'depth': float(depth_m),
                    'marker_area': area,
                    'frame_id': int(frame_id),
                }
            )

        if not candidates:
            raise RuntimeError('Detected ArUco markers have no valid depth')

        return max(candidates, key=lambda item: item['marker_area'])

    def _save_runtime_map(self) -> None:
        if not self.output_file:
            return

        output_path = Path(self.output_file).expanduser()
        output_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            'slot_info': self.slot_info,
            'class_to_slot': self.class_to_slot,
        }
        with output_path.open('w', encoding='utf-8') as f:
            yaml.safe_dump(payload, f, allow_unicode=True, sort_keys=False)
        self.get_logger().info(f'Saved QR map to {output_path}')

    def _scan_slot(self, slot_name: str | None = None) -> dict:
        deadline = time.monotonic() + self.scan_timeout_sec
        attempts = 0
        last_error = ''
        last_rgb_image: np.ndarray | None = None
        last_depth_image: np.ndarray | None = None
        last_frame_id: int | None = None
        with self._open_camera() as camera:
            try:
                while time.monotonic() < deadline and attempts < self.max_attempts:
                    attempts += 1
                    rgb_image, depth_image, frame_id = camera.return_data()
                    if rgb_image is None or depth_image is None:
                        time.sleep(0.05)
                        continue

                    last_rgb_image = rgb_image
                    last_depth_image = depth_image
                    last_frame_id = frame_id

                    try:
                        result = self._detect_best_marker(rgb_image, depth_image, frame_id)
                        result['slot_name'] = slot_name
                        if self.show_window:
                            vis = rgb_image.copy()
                            x1, y1, x2, y2 = result['bbox']
                            cx, cy = result['center_px']
                            label = (
                                f"{result['parsed_class']} "
                                f"({result['qr_text']}) "
                                f"id={result['marker_id']} "
                                f"{result['depth']:.2f}m"
                            )
                            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
                            cv2.circle(vis, (cx, cy), 5, (255, 0, 0), -1)
                            cv2.putText(
                                vis,
                                label,
                                (x1, max(20, y1 - 10)),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.6,
                                (0, 0, 255),
                                2,
                            )
                            cv2.imshow('ArUco QR Scan', vis)
                            cv2.waitKey(1)
                        return result
                    except RuntimeError as exc:
                        last_error = str(exc)
                        time.sleep(0.05)
                        continue

                self._save_failure_snapshot(
                    last_rgb_image,
                    last_depth_image,
                    slot_name,
                    last_error or 'QR scan failed within timeout',
                    last_frame_id,
                )
                raise RuntimeError(
                    f'QR scan failed within {self.scan_timeout_sec:.1f} seconds'
                    + (f': {last_error}' if last_error else '')
                )
            finally:
                if self.show_window:
                    cv2.destroyAllWindows()

    def _record_result(self, result: dict) -> None:
        slot_name = result.get('slot_name')
        if slot_name:
            parsed_class = str(result['parsed_class'])
            self.slot_info[str(slot_name)] = str(result['qr_text'])
            self.class_to_slot[parsed_class] = str(slot_name)
            self._save_runtime_map()

    def _publish_result(self, result: dict) -> None:
        msg = String()
        msg.data = json.dumps(result, ensure_ascii=False)
        self.qr_result_pub.publish(msg)

    def _publish_state(self, state: str, slot_name: str | None = None) -> None:
        msg = String()
        msg.data = f'{state}@{slot_name}' if slot_name else state
        self.qr_state_pub.publish(msg)
        self.get_logger().info(f'Published QR task state: {msg.data}')

    def scan_and_record(self, slot_name: str | None = None) -> dict:
        result = self._scan_slot(slot_name=slot_name)
        self.last_result = result
        self._record_result(result)
        self._publish_result(result)
        return result

    def handle_run_service(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        try:
            result = self.scan_and_record()
            response.success = True
            response.message = json.dumps(result, ensure_ascii=False)
            self._publish_state('qr_scan_done', str(result['qr_text']))
            self.get_logger().info('QR detection succeeded')
        except Exception as exc:  # noqa: BLE001
            response.success = False
            response.message = str(exc)
            self._publish_state('qr_scan_failed')
            self.get_logger().error(f'QR detection failed: {exc}')
        return response

    def on_trigger_received(self, msg: String) -> None:
        raw = msg.data.strip()
        self.get_logger().info(f'Received QR trigger: {raw}')
        parts = raw.split('@')
        command = parts[0]

        if command not in {'qr_scan', 'run_qr'}:
            self.get_logger().warn(f'Unknown QR trigger command: {command}')
            return

        slot_name = parts[1] if len(parts) >= 2 and parts[1] else None
        try:
            result = self.scan_and_record(slot_name=slot_name)
            self._publish_state('qr_scan_done', slot_name or str(result['qr_text']))
            self.get_logger().info(
                f'QR scan success: slot={slot_name}, '
                f'marker_id={result["marker_id"]}, '
                f'qr_text={result["qr_text"]}, depth={result["depth"]:.3f} m'
            )
        except Exception as exc:  # noqa: BLE001
            self._publish_state('qr_scan_failed', slot_name)
            self.get_logger().error(f'QR scan failed: {exc}')


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Run ArUco QR manager.',
        allow_abbrev=False,
    )
    parser.add_argument(
        '--camera-config-file',
        default=_default_camera_config_file(),
        help='path to camera_config.yaml',
    )
    parser.add_argument(
        '--output-file',
        default='',
        help='optional YAML file to save the runtime qr map',
    )
    parser.add_argument(
        '--scan-timeout-sec',
        type=float,
        default=3.0,
        help='timeout for each QR scan',
    )
    parser.add_argument(
        '--max-attempts',
        type=int,
        default=20,
        help='max frame polling attempts per scan',
    )
    parser.add_argument(
        '--show-window',
        action='store_true',
        help='show scan preview window',
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args, _ = _build_parser().parse_known_args(argv)

    rclpy.init(args=[])
    node = ArucoQrManagerNode(
        camera_config_file=args.camera_config_file,
        output_file=args.output_file or None,
        scan_timeout_sec=args.scan_timeout_sec,
        max_attempts=args.max_attempts,
        show_window=args.show_window,
    )

    try:
        rclpy.spin(node)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
