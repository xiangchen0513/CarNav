from __future__ import annotations

"""放置任务模块。

职责：
- 接收 `maintask` 注入的共享 `Xarm6`
- 接收 `maintask` 注入的最终物品到槽位映射并执行放置流程
- 放置阶段短暂调用相机做识别，识别结束后立即关闭相机

当前实现和 `grasp_task` 保持同一层级的任务编排风格。
"""

import argparse
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from msg_interfaces.msg import GripperPose
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from .apps.arm_manager import Xarm6
from .apps.getRealsense import Realsense2Part
from .apps.trans_utils import Cartesian2Homogeneous, get_depth_at_bbox_center, pixel_to_camera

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


def _default_arm_pose_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'arm_pose.yaml',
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


def _load_camera_extrinsics(camera_config_file: str) -> np.ndarray:
    config_path = Path(camera_config_file).expanduser()
    if not config_path.is_file():
        raise FileNotFoundError(f'camera config file not found: {config_path}')

    with config_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    camera = data.get('camera', {})
    extrinsics = camera.get('extrinsics_cam2gripper', None)
    if extrinsics is None:
        raise ValueError(f'extrinsics_cam2gripper missing in {config_path}')

    T_cam2gripper = np.asarray(extrinsics, dtype=float)
    if T_cam2gripper.shape != (4, 4):
        raise ValueError(f'invalid extrinsics_cam2gripper shape: {T_cam2gripper.shape}')

    return T_cam2gripper.astype(np.float64)


def _load_arm_poses(arm_pose_file: str) -> dict[str, tuple[float, float, float, float, float, float]]:
    pose_path = Path(arm_pose_file).expanduser()
    if not pose_path.is_file():
        raise FileNotFoundError(f'arm pose file not found: {pose_path}')

    with pose_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    raw_poses = data.get('arm_poses', {})
    if not isinstance(raw_poses, dict):
        raise ValueError(f'invalid arm_poses format in {pose_path}: expected a mapping')

    poses: dict[str, tuple[float, float, float, float, float, float]] = {}
    for name, pose in raw_poses.items():
        if not isinstance(pose, (list, tuple)) or len(pose) != 6:
            raise ValueError(f'invalid arm pose format for {name} in {pose_path}: {pose}')
        poses[str(name)] = (
            float(pose[0]),
            float(pose[1]),
            float(pose[2]),
            float(pose[3]),
            float(pose[4]),
            float(pose[5]),
        )

    if not poses:
        raise ValueError(f'no arm poses found in {pose_path}')

    return poses


def _marker_text(marker_id: int) -> str:
    return f'aruco_{int(marker_id)}'


_DEFAULT_MARKER_CLASS_MAP: dict[int, str] = {
    1: 'item_a',
    2: 'item_b',
    3: 'item_c',
    4: 'item_d',
}


@dataclass(frozen=True)
class PlaceResult:
    success: bool
    target_slot_name: str
    item_name: str | None = None
    detection: dict | None = None
    stage: str = 'done'
    error_message: str = ''


class PlaceTask(Node):
    """放置任务编排类。"""

    def __init__(
        self,
        xarm: Xarm6,
        camera_config_file: str | None = None,
        arm_pose_file: str | None = None,
        detect_timeout_sec: float = 3.0,
        max_attempts: int = 20,
        move_timeout_sec: float = 60.0,
        default_observe_pose_name: str = 'observe_e',
        default_place_pose_name: str = 'place_e',
        default_retreat_pose_name: str = 'hold',
        place_approach_lift_mm: float = 60.0,
        place_forward_offset_mm: float = 50.0,
        place_height_offset_mm: float = 30.0,
        use_vision_place: bool = True,
        show_window: bool = False,
    ) -> None:
        super().__init__('place_task')

        if xarm is None:
            raise ValueError('xarm is required for PlaceTask')
        if aruco is None:
            raise RuntimeError('opencv-contrib-python is required for ArUco detection')
        if cv2 is None:
            raise RuntimeError('opencv-python is not installed, cannot start place task')

        self.xarm = xarm
        self.camera_config_file = camera_config_file or _default_camera_config_file()
        self.arm_pose_file = arm_pose_file or _default_arm_pose_file()
        self.cam_intrinsics = _load_camera_intrinsics(self.camera_config_file)
        self.T_cam2gripper = _load_camera_extrinsics(self.camera_config_file)
        self.arm_poses = _load_arm_poses(self.arm_pose_file)
        self.detect_timeout_sec = float(detect_timeout_sec)
        self.max_attempts = int(max_attempts)
        self.move_timeout_sec = float(move_timeout_sec)
        self.default_observe_pose_name = default_observe_pose_name
        self.default_place_pose_name = default_place_pose_name
        self.default_retreat_pose_name = default_retreat_pose_name
        self.place_approach_lift_mm = float(place_approach_lift_mm)
        self.place_forward_offset_mm = float(place_forward_offset_mm)
        self.place_height_offset_mm = float(place_height_offset_mm)
        self.use_vision_place = bool(use_vision_place)
        self.show_window = bool(show_window)
        if self.show_window and not os.environ.get('DISPLAY'):
            raise RuntimeError(
                'show_window is enabled but DISPLAY is not set. '
                'Use ssh -X / ssh -Y or run on a desktop session.'
            )

        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_50)
        self.parameters = aruco.DetectorParameters()
        self.marker_class_map = dict(_DEFAULT_MARKER_CLASS_MAP)
        self.slot_map: dict[str, str] = {}
        self.latest_arm_pose: list[float] | None = None

        self.arm_pose_sub = self.create_subscription(
            GripperPose,
            '/arm_pose',
            self._on_arm_pose,
            10,
        )

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._spin_thread = threading.Thread(
            target=self._executor.spin,
            daemon=True,
        )
        self._spin_thread.start()

    def close(self) -> None:
        """释放内部资源。"""
        try:
            if hasattr(self, '_executor') and self._executor is not None:
                self._executor.shutdown()
            if hasattr(self, '_spin_thread') and self._spin_thread is not None:
                self._spin_thread.join(timeout=1.0)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Failed to destroy place task executor: {exc}')

    def update_slot_map(self, slot_map: dict[str, str]) -> None:
        """注入 `物品类别 -> 槽位` 的最终映射关系。"""
        self.slot_map = dict(slot_map)

    @staticmethod
    def _normalize_observe_pose_name(name: str) -> str:
        value = name.strip()
        if value in ('observe', 'left', 'left_view', 'right', 'right_view'):
            return 'observe_e'
        return value

    @staticmethod
    def _normalize_place_pose_name(name: str) -> str:
        value = name.strip()
        if value in ('place', 'left_place', 'right_place'):
            return 'place_e'
        if value == 'grasp_hold':
            return 'place_d'
        return value

    def _on_arm_pose(self, msg: GripperPose) -> None:
        self.latest_arm_pose = [
            float(msg.x),
            float(msg.y),
            float(msg.z),
            float(msg.rx),
            float(msg.ry),
            float(msg.rz),
        ]

    def _load_pose_from_name(self, pose_name: str) -> tuple[float, float, float, float, float, float]:
        normalized = self._normalize_observe_pose_name(pose_name)
        pose = self.arm_poses.get(normalized)
        if pose is None:
            pose = self.arm_poses.get(self._normalize_place_pose_name(pose_name))
        if pose is None:
            raise KeyError(f'arm pose not found: {pose_name}')
        return pose

    def _wait_for_arm_pose(self, timeout_sec: float = 3.0) -> list[float]:
        deadline = time.monotonic() + float(timeout_sec)
        while time.monotonic() < deadline:
            if self.latest_arm_pose is not None:
                return self.latest_arm_pose
            time.sleep(0.05)
        raise TimeoutError('timed out waiting for /arm_pose feedback')

    def _open_camera(self) -> Realsense2Part:
        self.get_logger().info('Opening RealSense camera for place task')
        return Realsense2Part(
            is_colormap=False,
            is_filter=False,
            is_fps=False,
        )

    def _detect_markers(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray,
        frame_id: int,
    ) -> list[dict]:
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

        return candidates

    def _detect_best_marker(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray,
        frame_id: int,
    ) -> dict:
        candidates = self._detect_markers(rgb_image, depth_image, frame_id)
        return max(candidates, key=lambda item: item['marker_area'])

    def _scan_place_scene(self, target_slot_name: str) -> dict:
        deadline = time.monotonic() + self.detect_timeout_sec
        attempts = 0
        last_error = ''

        with self._open_camera() as camera:
            try:
                while time.monotonic() < deadline and attempts < self.max_attempts:
                    attempts += 1
                    rgb_image, depth_image, frame_id = camera.return_data()
                    if rgb_image is None or depth_image is None:
                        time.sleep(0.05)
                        continue

                    try:
                        result = self._detect_best_marker(rgb_image, depth_image, frame_id)
                        result['target_slot_name'] = target_slot_name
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
                            cv2.imshow('PlaceTask QR Scan', vis)
                            cv2.waitKey(1)
                        return result
                    except RuntimeError as exc:
                        last_error = str(exc)
                        time.sleep(0.05)
            finally:
                if self.show_window:
                    cv2.destroyAllWindows()

        raise RuntimeError(
            f'place scene scan failed within {self.detect_timeout_sec:.1f} seconds'
            + (f': {last_error}' if last_error else '')
        )

    def _compute_place_poses(
        self,
        detection: dict,
        observe_pose_name: str,
        simulate: bool = False,
    ) -> tuple[list[float], list[float]]:
        depth = float(detection.get('depth', 0.0))
        center_px = detection.get('center_px')
        if not isinstance(center_px, (list, tuple)) or len(center_px) != 2:
            raise ValueError('invalid detection center_px')
        if depth <= 0.0:
            raise ValueError('invalid detection depth')

        cx = float(center_px[0])
        cy = float(center_px[1])
        self.get_logger().info(
            f'Detected place target at ({cx:.1f}, {cy:.1f}), depth={depth:.3f} m'
        )

        if simulate and self.latest_arm_pose is None:
            arm_current_pose = self._load_pose_from_name(observe_pose_name)
            self.get_logger().info(
                'Using observe pose as reference arm pose for simulation: '
                f'{observe_pose_name}'
            )
        else:
            arm_current_pose = self._wait_for_arm_pose(timeout_sec=3.0)

        pt_cam = pixel_to_camera(cx, cy, depth, self.cam_intrinsics)
        RT_obj2cam = np.identity(4)
        RT_obj2cam[:3, 3] = np.asarray(pt_cam, dtype=float) * 1000.0

        RT_cam2gri = self.T_cam2gripper.copy()
        RT_cam2gri[:3, 3] *= 1000.0

        RT_gripper2base = Cartesian2Homogeneous(arm_current_pose)
        RT_gripper2base[:3, 3] *= 1000.0

        RT_obj2base = RT_gripper2base.dot(RT_cam2gri.dot(RT_obj2cam))
        target_xyz = RT_obj2base[:3, 3].astype(float)

        # 视觉检测出的二维码中心通常只是“参考点”。
        # 最终释放点在 base 坐标系 x 正方向偏移一点，并额外抬高，
        # 避免压到桌面或直接落在码面上。
        release_xyz = target_xyz.copy()
        release_xyz[0] += self.place_forward_offset_mm
        release_xyz[2] += self.place_height_offset_mm

        approach_xyz = release_xyz.copy()
        approach_xyz[2] += self.place_approach_lift_mm

        # 这里按右手系将末端在 base 平面内旋转 90°，
        # 让夹爪朝向 base 的 y 正方向。
        approach_pose = [
            float(approach_xyz[0]),
            float(approach_xyz[1]),
            float(approach_xyz[2]),
            -180.0,
            0.0,
            90.0,
        ]
        release_pose = [
            float(release_xyz[0]),
            float(release_xyz[1]),
            float(release_xyz[2]),
            -180.0,
            0.0,
            90.0,
        ]
        return approach_pose, release_pose

    def _validate_target(self, target_slot_name: str, item_name: str | None) -> None:
        if not self.slot_map:
            return
        if item_name is None:
            return
        mapped_slot = self.slot_map.get(item_name)
        if mapped_slot is None:
            raise KeyError(f'no slot mapped for item: {item_name}')
        if mapped_slot != target_slot_name:
            raise KeyError(
                f'item {item_name} should go to {mapped_slot}, not {target_slot_name}'
            )

    def run_place(
        self,
        target_slot_name: str,
        item_name: str | None = None,
        observe_pose_name: str | None = None,
        place_pose_name: str | None = None,
        use_vision_place: bool | None = None,
        simulate: bool = False,
    ) -> PlaceResult:
        """执行放置流程。"""
        observe_pose_name = self._normalize_observe_pose_name(
            observe_pose_name or self.default_observe_pose_name
        )
        place_pose_name = self._normalize_place_pose_name(
            place_pose_name or self.default_place_pose_name
        )
        vision_place_enabled = self.use_vision_place if use_vision_place is None else bool(use_vision_place)

        self.get_logger().info(
            f'Start place flow: item={item_name}, slot={target_slot_name}, '
            f'observe_pose={observe_pose_name}, place_pose={place_pose_name}, '
            f'simulate={simulate}, vision_place={vision_place_enabled}'
        )

        detection: dict | None = None
        stage = 'move_observe'
        moved_to_retreat = False

        try:
            self._validate_target(target_slot_name, item_name)

            stage = 'move_observe'
            if not simulate:
                if not self.xarm.move_arm_to_target(
                    observe_pose_name,
                    timeout_sec=self.move_timeout_sec,
                ):
                    raise RuntimeError(f'failed to move to observe pose: {observe_pose_name}')

            stage = 'move_place'
            if vision_place_enabled:
                stage = 'detect'
                detection = self._scan_place_scene(target_slot_name)
                self.get_logger().info(
                    f'Place scene detected: class={detection.get("parsed_class")}, '
                    f'id={detection.get("marker_id")}, depth={detection.get("depth"):.3f} m'
                )

                approach_pose, release_pose = self._compute_place_poses(
                    detection,
                    observe_pose_name=observe_pose_name,
                    simulate=simulate,
                )
                self.get_logger().info(
                    'Vision place pose computed: '
                    f'approach=({approach_pose[0]:.1f}, {approach_pose[1]:.1f}, {approach_pose[2]:.1f}), '
                    f'release=({release_pose[0]:.1f}, {release_pose[1]:.1f}, {release_pose[2]:.1f}), '
                    f'x_offset=+{self.place_forward_offset_mm:.1f}mm, '
                    f'height_offset={self.place_height_offset_mm:.1f}mm'
                )
                if not simulate:
                    if not self.xarm.move_arm_to_pose(*approach_pose, timeout_sec=self.move_timeout_sec):
                        raise RuntimeError('failed to move to vision approach pose')
                    if not self.xarm.move_arm_to_pose(*release_pose, timeout_sec=self.move_timeout_sec):
                        raise RuntimeError('failed to move to vision release pose')
            else:
                self.get_logger().info(
                    'Vision place disabled, using conservative fixed place pose '
                    f'{place_pose_name} without ArUco closed-loop'
                )
                if not simulate:
                    if not self.xarm.move_arm_to_target(
                        place_pose_name,
                        timeout_sec=self.move_timeout_sec,
                    ):
                        raise RuntimeError(f'failed to move to place pose: {place_pose_name}')

            stage = 'release'
            if not simulate:
                if not self.xarm.open_gripper(timeout_sec=8.0):
                    raise RuntimeError('failed to open gripper')
                time.sleep(0.5)

            stage = 'retreat'
            if not simulate:
                if not self.xarm.move_arm_to_target(
                    self.default_retreat_pose_name,
                    timeout_sec=self.move_timeout_sec,
                ):
                    raise RuntimeError(
                        f'failed to move to retreat pose: {self.default_retreat_pose_name}'
                    )
                moved_to_retreat = True

            self.get_logger().info('Place flow completed successfully')
            return PlaceResult(
                success=True,
                target_slot_name=target_slot_name,
                item_name=item_name,
                detection=detection,
                stage='done',
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Place flow failed: {exc}')
            return PlaceResult(
                success=False,
                target_slot_name=target_slot_name,
                item_name=item_name,
                detection=detection,
                stage=stage,
                error_message=str(exc),
            )
        finally:
            if not moved_to_retreat:
                try:
                    self.get_logger().info(
                        'Best-effort move to retreat pose after place flow: '
                        f'{self.default_retreat_pose_name}'
                    )
                    if not simulate:
                        self.xarm.move_arm_to_target(
                            self.default_retreat_pose_name,
                            timeout_sec=self.move_timeout_sec,
                        )
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warn(f'Failed to move to retreat pose: {exc}')


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Run a single place flow.',
        allow_abbrev=False,
    )
    parser.add_argument(
        '--target-slot',
        default='E1',
        help='target E slot name, e.g. E1',
    )
    parser.add_argument(
        '--item-name',
        default=None,
        help='item class name to place, e.g. item_a',
    )
    parser.add_argument(
        '--observe-pose',
        default='observe_e',
        help='named arm observe pose, e.g. observe_e',
    )
    parser.add_argument(
        '--place-pose',
        default='place_e',
        help='fallback named place pose, used when vision place is disabled',
    )
    parser.add_argument(
        '--camera-config-file',
        default=_default_camera_config_file(),
        help='path to camera_config.yaml',
    )
    parser.add_argument(
        '--arm-pose-file',
        default=_default_arm_pose_file(),
        help='path to arm_pose.yaml',
    )
    parser.add_argument(
        '--detect-timeout-sec',
        type=float,
        default=3.0,
        help='timeout for ArUco detection',
    )
    parser.add_argument(
        '--max-attempts',
        type=int,
        default=20,
        help='maximum detection attempts',
    )
    parser.add_argument(
        '--move-timeout-sec',
        type=float,
        default=60.0,
        help='timeout for arm motion',
    )
    parser.add_argument(
        '--no-vision-place',
        action='store_true',
        help='disable vision-based place pose calculation',
    )
    parser.add_argument(
        '--simulate',
        action='store_true',
        help='simulate a single place flow without commanding the arm or gripper',
    )
    parser.add_argument(
        '--show-window',
        action='store_true',
        help='show camera preview while detecting',
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args, _ = _build_parser().parse_known_args(argv)

    rclpy.init(args=[])
    xarm = Xarm6(arm_pose_file=args.arm_pose_file)
    xarm_executor = SingleThreadedExecutor()
    xarm_executor.add_node(xarm)
    xarm_spin_thread = threading.Thread(
        target=xarm_executor.spin,
        daemon=True,
    )
    xarm_spin_thread.start()

    node = PlaceTask(
        xarm=xarm,
        camera_config_file=args.camera_config_file,
        arm_pose_file=args.arm_pose_file,
        detect_timeout_sec=args.detect_timeout_sec,
        max_attempts=args.max_attempts,
        move_timeout_sec=args.move_timeout_sec,
        default_observe_pose_name=args.observe_pose,
        default_place_pose_name=args.place_pose,
        use_vision_place=not args.no_vision_place,
        show_window=args.show_window,
    )

    try:
        result = node.run_place(
            target_slot_name=args.target_slot,
            item_name=args.item_name,
            observe_pose_name=args.observe_pose,
            place_pose_name=args.place_pose,
            simulate=args.simulate,
        )
        return 0 if result.success else 1
    except KeyboardInterrupt:
        return 0
    finally:
        node.close()
        node.destroy_node()
        try:
            xarm_executor.shutdown()
            xarm_spin_thread.join(timeout=1.0)
        except Exception:
            pass
        xarm.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
