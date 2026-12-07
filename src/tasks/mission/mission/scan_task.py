from __future__ import annotations

"""二维码首轮扫描任务编排。

职责：
- 在 E 区四个点位依次完成扫码
- 只记录槽位到 ArUco 编号的映射

最终的 `E区 -> 物品` 映射由 `maintask` 在第三阶段结束时生成。
这个任务和 `grasp_task`、`place_task` 同级，都是任务层编排。
相机只在任务执行期间打开，任务结束后关闭。
"""

import os
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from .apps.getRealsense import Realsense2Part
from .apps.trans_utils import get_depth_at_bbox_center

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
        'qr_slot_scan_raw.yaml',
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


@dataclass(frozen=True)
class ScanResult:
    success: bool
    slot_info: dict[str, str]
    class_to_slot: dict[str, str]
    scan_records: list[dict] = field(default_factory=list)
    output_file: str = ''
    stage: str = 'done'
    error_message: str = ''


class ScanTask(Node):
    """二维码首轮扫描任务。"""

    def __init__(
        self,
        camera_config_file: str | None = None,
        output_file: str | None = None,
        scan_timeout_sec: float = 5.0,
        max_attempts: int = 20,
        show_window: bool = False,
    ) -> None:
        super().__init__('scan_task')

        if aruco is None:
            raise RuntimeError('opencv-contrib-python is required for ArUco detection')
        if cv2 is None:
            raise RuntimeError('opencv-python is not installed, cannot start scan task')

        self.camera_config_file = camera_config_file or _default_camera_config_file()
        self.cam_intrinsics = _load_camera_intrinsics(self.camera_config_file)
        self.output_file = output_file or _default_output_file()
        self.scan_timeout_sec = float(scan_timeout_sec)
        self.max_attempts = int(max_attempts)
        self.show_window = bool(show_window)
        self.warmup_frames = 5
        if self.show_window and not os.environ.get('DISPLAY'):
            raise RuntimeError(
                'show_window is enabled but DISPLAY is not set. '
                'Use ssh -X / ssh -Y or run on a desktop session.'
            )

        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_50)
        self.parameters = aruco.DetectorParameters()

        self.slot_info: dict[str, str] = {}
        self.class_to_slot: dict[str, str] = {}
        self.last_result: dict | None = None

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

    def close(self) -> None:
        """释放任务资源。"""
        self._stop_camera_if_needed()

    def _stop_camera_if_needed(self) -> None:
        # 保留接口语义，当前相机由上下文管理，不持有长期句柄。
        return

    def _open_camera(self) -> Realsense2Part:
        self.get_logger().info('Opening RealSense camera for QR scan task')
        return Realsense2Part(
            is_colormap=False,
            is_filter=False,
            is_fps=False,
        )

    def _detect_best_marker(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray,
        frame_id: int,
    ) -> dict:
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
        output_path = Path(self.output_file).expanduser()
        output_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            'slot_info': self.slot_info,
            'class_to_slot': self.class_to_slot,
        }
        with output_path.open('w', encoding='utf-8') as f:
            yaml.safe_dump(payload, f, allow_unicode=True, sort_keys=False)
        self.get_logger().info(f'Saved QR map to {output_path}')

    def save_runtime_map(self) -> None:
        """公开保存当前原始扫描结果。"""
        self._save_runtime_map()

    def get_slot_info(self) -> dict[str, str]:
        """读取当前槽位到二维码文本的映射。"""
        return dict(self.slot_info)

    def get_class_to_slot_map(self) -> dict[str, str]:
        """读取当前物体类别到槽位的映射。"""
        return dict(self.class_to_slot)

    def get_runtime_map(self) -> dict[str, dict[str, str]]:
        """读取当前完整映射。"""
        return {
            'slot_info': self.get_slot_info(),
            'class_to_slot': self.get_class_to_slot_map(),
        }

    def _scan_slot(self, slot_name: str | None = None) -> dict:
        deadline = time.monotonic() + self.scan_timeout_sec
        attempts = 0
        last_error = ''
        last_rgb_image: np.ndarray | None = None
        last_depth_image: np.ndarray | None = None
        last_frame_id: int | None = None

        with self._open_camera() as camera:
            warmup_ok_frames = 0
            while time.monotonic() < deadline and attempts < self.max_attempts:
                attempts += 1
                rgb_image, depth_image, frame_id = camera.return_data()
                if rgb_image is None or depth_image is None:
                    time.sleep(0.05)
                    continue

                last_rgb_image = rgb_image
                last_depth_image = depth_image
                last_frame_id = frame_id

                if warmup_ok_frames < self.warmup_frames:
                    warmup_ok_frames += 1
                    time.sleep(0.05)
                    continue

                try:
                    result = self._detect_best_marker(rgb_image, depth_image, frame_id)
                    result['slot_name'] = slot_name
                    if self.show_window:
                        vis = rgb_image.copy()
                        x1, y1, x2, y2 = result['bbox']
                        cx, cy = result['center_px']
                        label = (
                            f"marker={result['marker_id']} "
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
                        cv2.imshow('ScanTask QR Scan', vis)
                        cv2.waitKey(1)
                    return result
                except RuntimeError as exc:
                    last_error = str(exc)
                    time.sleep(0.05)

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

    def _record_result(self, result: dict) -> None:
        slot_name = result.get('slot_name')
        if slot_name:
            self.slot_info[str(slot_name)] = str(result['qr_text'])

    def scan_and_record(self, slot_name: str | None = None) -> dict:
        """扫描单个点位并记录槽位到 ArUco 编号的原始结果。"""
        self.get_logger().info(f'Start scan_and_record at slot: {slot_name}')
        result = self._scan_slot(slot_name=slot_name)
        self.last_result = result
        self._record_result(result)
        self.get_logger().info(
            'scan_and_record result: '
            f'slot={result.get("slot_name")}, '
            f'qr={result.get("qr_text")}, '
            f'marker_id={result.get("marker_id")}, '
            f'depth={result.get("depth"):.3f}m, '
            f'frame={result.get("frame_id")}'
        )
        return result

    def scan_points(self, slot_names: list[str]) -> ScanResult:
        """按顺序扫描一组点位，并返回原始扫描结果。"""
        scan_records: list[dict] = []
        stage = 'scan'
        try:
            for slot_name in slot_names:
                self.get_logger().info(f'Start QR scan at slot: {slot_name}')
                result = self.scan_and_record(slot_name=slot_name)
                scan_records.append(result)
                self.get_logger().info(
                    f'QR scan finished for {slot_name}: '
                    f'marker_id={result.get("marker_id")} -> {result.get("qr_text")}'
                )
            self.get_logger().info('QR scan stage completed successfully')
            return ScanResult(
                success=True,
                slot_info=self.get_slot_info(),
                class_to_slot=self.get_class_to_slot_map(),
                scan_records=scan_records,
                output_file=self.output_file,
                stage='done',
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'QR scan stage failed: {exc}')
            return ScanResult(
                success=False,
                slot_info=self.get_slot_info(),
                class_to_slot=self.get_class_to_slot_map(),
                scan_records=scan_records,
                output_file=self.output_file,
                stage=stage,
                error_message=str(exc),
            )


def main() -> None:
    raise NotImplementedError('scan task entry is not implemented yet')
