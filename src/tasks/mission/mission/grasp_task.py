from __future__ import annotations

"""单点单抓的抓取任务编排。

职责：
- 移动机械臂到观察位
- 在需要时临时启动 YOLO+相机完成一次识别
- 将识别结果转换为抓取位姿
- 直接调用 Xarm6 执行抓取和收尾动作

这个模块不再通过 `/arm_trigger` 中转机械臂动作，YOLO 识别改为本地
按需启动相机完成，不再依赖外部 `/run_yolo_detection` 服务。
"""

import argparse
import json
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
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from msg_interfaces.msg import GripperPose

from .apps.arm_manager import Xarm6
from .apps.getRealsense import Realsense2Part
from .apps.yolo_manager import (
    YOLO,
    torch,
    _default_classes_file,
    _default_model_path,
    _load_camera_intrinsics,
    _load_class_names,
)
from .apps.trans_utils import (
    Cartesian2Homogeneous,
    get_depth_at_bbox_center,
    pixel_to_camera,
)


def _default_camera_config_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'camera_config.yaml',
    )


def _load_camera_config(camera_config_file: str) -> tuple[np.ndarray, np.ndarray]:
    config_path = Path(camera_config_file).expanduser()
    if not config_path.is_file():
        raise FileNotFoundError(f'camera config file not found: {config_path}')

    with config_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    camera = data.get('camera', {})
    cam_intrinsics = np.asarray(camera.get('intrinsics'), dtype=float)
    if cam_intrinsics.shape != (3, 3):
        raise ValueError(f'invalid intrinsics shape: {cam_intrinsics.shape}')

    extrinsics = camera.get('extrinsics_cam2gripper', None)
    if extrinsics is None:
        raise ValueError(f'extrinsics_cam2gripper missing in {config_path}')
    T_cam2gripper = np.asarray(extrinsics, dtype=float)
    if T_cam2gripper.shape != (4, 4):
        raise ValueError(f'invalid extrinsics_cam2gripper shape: {T_cam2gripper.shape}')

    return cam_intrinsics.astype(np.float64), T_cam2gripper.astype(np.float64)


class _LocalYoloDetector:
    """本地 YOLO 检测器。

    仅在一次识别过程中临时打开相机，识别结束后立刻关闭相机。
    """

    def __init__(
        self,
        camera_config_file: str,
        model_path: str | None = None,
        classes_file: str | None = None,
        use_cpu: bool = True,
        detect_conf: float = 0.35,
        show_window: bool = False,
        detect_timeout_sec: float = 2.0,
        warmup_frames: int = 10,
        vote_frames: int = 5,
        min_class_votes: int = 3,
    ) -> None:
        if YOLO is None or torch is None:
            raise RuntimeError(
                'ultralytics/torch are not installed, cannot start YOLO detector'
            )
        if cv2 is None:
            raise RuntimeError('opencv-python is not installed, cannot start YOLO detector')

        self.camera_config_file = camera_config_file
        self.cam_intrinsics = _load_camera_intrinsics(self.camera_config_file)
        self.detect_conf = float(detect_conf)
        self.detect_timeout_sec = float(detect_timeout_sec)
        self.warmup_frames = max(0, int(warmup_frames))
        self.vote_frames = max(1, int(vote_frames))
        self.min_class_votes = max(1, int(min_class_votes))
        self.show_window = bool(show_window)
        if self.show_window and not os.environ.get('DISPLAY'):
            raise RuntimeError(
                'show_window is enabled but DISPLAY is not set. '
                'Use ssh -X / ssh -Y or run on a desktop session.'
            )
        self.device = (
            torch.device('cuda:0')
            if (not use_cpu and torch.cuda.is_available())
            else torch.device('cpu')
        )

        self.model_path = model_path or _default_model_path()
        self.classes_file = classes_file or _default_classes_file()
        self.model = YOLO(self.model_path)
        self.class_names = _load_class_names(self.classes_file, self.model.names)
        self.model.predict(
            source=np.zeros((640, 480, 3), dtype=np.uint8),
            device=self.device,
            verbose=False,
        )

    def _predict_frame(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray,
    ) -> list[dict]:
        results = self.model.predict(
            source=rgb_image,
            conf=self.detect_conf,
            imgsz=640,
            device=self.device,
            verbose=False,
        )[0]
        boxes = results.boxes
        if boxes is None or len(boxes) == 0:
            return []

        detections: list[dict] = []
        for idx in range(len(boxes)):
            xyxy = boxes.xyxy[idx].cpu().numpy().astype(int).tolist()
            class_id = int(boxes.cls[idx].cpu().item())
            confidence = float(boxes.conf[idx].cpu().item())
            detection = self._build_detection(class_id, confidence, xyxy, depth_image)
            if detection:
                detections.append(detection)
        return detections

    def _draw_detections(self, rgb_image: np.ndarray, detections: list[dict]) -> None:
        if not self.show_window:
            return

        vis = rgb_image.copy()
        for det in detections:
            x1, y1, x2, y2 = det['bbox']
            cx, cy = det['center_px']
            label = (
                f"{det['class_name']} {det['confidence']:.2f} "
                f"({cx},{cy}) {det['depth']:.2f}m"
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
        cv2.imshow('YOLO Detection + Depth', vis)
        cv2.waitKey(1)

    def _wait_camera_warmup(self, camera: Realsense2Part, deadline: float) -> None:
        if self.warmup_frames <= 0:
            return

        discarded = 0
        last_frame_id = None
        while time.monotonic() < deadline and discarded < self.warmup_frames:
            rgb_image, depth_image, frame_id = camera.return_data()
            if rgb_image is None or depth_image is None:
                time.sleep(0.05)
                continue
            if frame_id == last_frame_id:
                time.sleep(0.02)
                continue
            last_frame_id = frame_id
            discarded += 1
            time.sleep(0.01)

        if discarded < self.warmup_frames:
            raise RuntimeError(
                f'Camera warmup timed out after {discarded}/{self.warmup_frames} frames'
            )

    def _select_voted_detection(self, candidates: list[dict]) -> dict | None:
        by_class: dict[str, list[dict]] = {}
        for candidate in candidates:
            class_name = str(candidate.get('class_name', ''))
            if not class_name:
                continue
            by_class.setdefault(class_name, []).append(candidate)

        if not by_class:
            return None

        class_name, class_candidates = max(
            by_class.items(),
            key=lambda item: (
                len(item[1]),
                sum(float(det.get('confidence', 0.0)) for det in item[1])
                / max(1, len(item[1])),
            ),
        )
        if len(class_candidates) < self.min_class_votes:
            return None

        best_detection = max(
            class_candidates,
            key=lambda item: float(item.get('confidence', 0.0)),
        ).copy()
        best_detection['vote_class_name'] = class_name
        best_detection['vote_count'] = len(class_candidates)
        best_detection['vote_total'] = len(candidates)
        best_detection['vote_avg_confidence'] = round(
            sum(float(det.get('confidence', 0.0)) for det in class_candidates)
            / len(class_candidates),
            4,
        )
        return best_detection

    def _build_detection(
        self,
        class_id: int,
        confidence: float,
        bbox: list[int],
        depth_image: np.ndarray,
    ) -> dict:
        x1, y1, x2, y2 = bbox
        cx = int((x1 + x2) / 2)
        cy = int((y1 + y2) / 2)
        depth_m = get_depth_at_bbox_center(depth_image, bbox)
        if depth_m <= 0.0:
            return {}

        class_name = self.class_names[class_id] if class_id < len(self.class_names) else str(class_id)
        position_m = pixel_to_camera(cx, cy, depth_m, self.cam_intrinsics)

        return {
            'class_id': int(class_id),
            'class_name': class_name,
            'confidence': round(float(confidence), 4),
            'bbox': [x1, y1, x2, y2],
            'center_px': [cx, cy],
            'depth': float(depth_m),
            'position_m': {
                'x': round(float(position_m[0]), 4),
                'y': round(float(position_m[1]), 4),
                'z': round(float(position_m[2]), 4),
            },
        }

    def detect_once(self) -> dict:
        with Realsense2Part(
            is_colormap=False,
            is_filter=False,
            is_fps=False,
            camera_config_file=self.camera_config_file,
        ) as camera:
            deadline = time.monotonic() + self.detect_timeout_sec
            self._wait_camera_warmup(camera, deadline)
            frame_candidates: list[dict] = []
            all_detections: list[dict] = []
            last_frame_id = None
            last_rgb_image = None
            while time.monotonic() < deadline:
                rgb_image, depth_image, frame_id = camera.return_data()
                if rgb_image is None or depth_image is None:
                    time.sleep(0.05)
                    continue
                if frame_id == last_frame_id:
                    time.sleep(0.02)
                    continue
                last_frame_id = frame_id
                last_rgb_image = rgb_image

                detections = self._predict_frame(rgb_image, depth_image)
                if not detections:
                    time.sleep(0.05)
                    continue

                for detection in detections:
                    detection['frame_id'] = int(frame_id)
                all_detections.extend(detections)

                frame_best = max(detections, key=lambda item: item['confidence'])
                frame_candidates.append(frame_best)
                self._draw_detections(rgb_image, detections)

                if len(frame_candidates) < self.vote_frames:
                    time.sleep(0.02)
                    continue

                best_detection = self._select_voted_detection(frame_candidates)
                if best_detection is None:
                    time.sleep(0.05)
                    continue

                payload = {
                    'frame_id': int(frame_id),
                    'detections': all_detections,
                    'frame_candidates': frame_candidates,
                    'best_detection': best_detection,
                    'class_name': best_detection['class_name'],
                    'confidence': best_detection['confidence'],
                    'depth': best_detection['depth'],
                    'center_px': best_detection['center_px'],
                    'bbox': best_detection['bbox'],
                    'position_m': best_detection['position_m'],
                    'vote_count': best_detection.get('vote_count'),
                    'vote_total': best_detection.get('vote_total'),
                    'vote_avg_confidence': best_detection.get('vote_avg_confidence'),
                }
                if last_rgb_image is not None:
                    self._draw_detections(last_rgb_image, [best_detection])
                return payload

            raise RuntimeError(
                f'YOLO detection timed out waiting for stable voted detection '
                f'after {self.detect_timeout_sec:.1f} seconds'
            )

    def close(self) -> None:
        if self.show_window:
            cv2.destroyAllWindows()


@dataclass(frozen=True)
class GraspResult:
    success: bool
    observe_pose_name: str
    hold_pose_name: str
    detection: dict | None = None
    stage: str = 'done'
    error_message: str = ''


class GraspTask(Node):
    """单点单抓的抓取任务编排节点。"""

    def __init__(
        self,
        camera_config_file: str | None = None,
        arm_pose_file: str | None = None,
        xarm: Xarm6 | None = None,
        yolo_timeout_sec: float = 10.0,
        move_timeout_sec: float = 60.0,
        grasp_timeout_sec: float = 120.0,
        max_detection_retries: int = 2,
        default_hold_pose_name: str = 'place_d',
        approach_lift_mm: float = 50.0,
        post_grasp_lift_mm: float = 150.0,
        yolo_model_path: str | None = None,
        yolo_classes_file: str | None = None,
        yolo_use_cpu: bool = True,
        yolo_detect_conf: float = 0.35,
        min_detection_confidence: float = 0.7,
        yolo_warmup_frames: int = 10,
        yolo_vote_frames: int = 5,
        yolo_min_class_votes: int = 3,
        yolo_preload_model: bool = True,
        gripper_prepare_timeout_sec: float = 5.0,
        yolo_show_window: bool = False,
    ) -> None:
        super().__init__('grasp_task')

        self.camera_config_file = camera_config_file or _default_camera_config_file()
        self.cam_intrinsics, self.T_cam2gripper = _load_camera_config(self.camera_config_file)

        self.yolo_timeout_sec = float(yolo_timeout_sec)
        self.move_timeout_sec = float(move_timeout_sec)
        self.grasp_timeout_sec = float(grasp_timeout_sec)
        self.max_detection_retries = max(1, int(max_detection_retries))
        self.default_hold_pose_name = default_hold_pose_name
        self.approach_lift_mm = float(approach_lift_mm)
        self.post_grasp_lift_mm = float(post_grasp_lift_mm)
        self.grasp_down_mm = 25.0
        self.min_detection_confidence = float(min_detection_confidence)
        self.gripper_prepare_timeout_sec = float(gripper_prepare_timeout_sec)
        self.arm_pose_sub = self.create_subscription(
            GripperPose,
            '/arm_pose',
            self._on_arm_pose,
            10,
        )

        self.latest_arm_pose: list[float] | None = None
        self._latest_arm_pose_source = ''
        self._yolo_detector: _LocalYoloDetector | None = None
        self._yolo_detector_config = {
            'camera_config_file': self.camera_config_file,
            'model_path': yolo_model_path,
            'classes_file': yolo_classes_file,
            'use_cpu': yolo_use_cpu,
            'detect_conf': yolo_detect_conf,
            'show_window': yolo_show_window,
            'detect_timeout_sec': self.yolo_timeout_sec,
            'warmup_frames': yolo_warmup_frames,
            'vote_frames': yolo_vote_frames,
            'min_class_votes': yolo_min_class_votes,
        }

        self._owns_xarm = xarm is None
        self.xarm = xarm or Xarm6(arm_pose_file=arm_pose_file)
        self._self_executor = SingleThreadedExecutor()
        self._self_executor.add_node(self)
        self._self_spin_thread = threading.Thread(
            target=self._self_executor.spin,
            daemon=True,
        )
        self._self_spin_thread.start()

        self._xarm_executor: SingleThreadedExecutor | None = None
        self._xarm_spin_thread: threading.Thread | None = None
        if self._owns_xarm:
            self._xarm_executor = SingleThreadedExecutor()
            self._xarm_executor.add_node(self.xarm)
            self._xarm_spin_thread = threading.Thread(
                target=self._xarm_executor.spin,
                daemon=True,
            )
            self._xarm_spin_thread.start()

        if yolo_preload_model:
            self._get_yolo_detector()

    def close(self) -> None:
        """释放内部资源。"""
        try:
            if hasattr(self, '_self_executor') and self._self_executor is not None:
                self._self_executor.shutdown()
            if hasattr(self, '_self_spin_thread') and self._self_spin_thread is not None:
                self._self_spin_thread.join(timeout=1.0)
            if self._xarm_executor is not None:
                self._xarm_executor.shutdown()
            if self._xarm_spin_thread is not None:
                self._xarm_spin_thread.join(timeout=1.0)
            if self._owns_xarm and hasattr(self, 'xarm') and self.xarm is not None:
                self.xarm.destroy_node()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Failed to destroy xarm node: {exc}')

        try:
            if self._yolo_detector is not None:
                self._yolo_detector.close()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Failed to destroy local yolo detector: {exc}')

    def _on_arm_pose(self, msg: GripperPose) -> None:
        self.latest_arm_pose = [
            float(msg.x),
            float(msg.y),
            float(msg.z),
            float(msg.rx),
            float(msg.ry),
            float(msg.rz),
        ]
        self._latest_arm_pose_source = '/arm_pose'

    @staticmethod
    def _normalize_observe_pose_name(name: str) -> str:
        value = name.strip()
        if value in ('left', 'left_view', 'right', 'right_view', 'observe'):
            return 'observe_d'
        return value

    @staticmethod
    def _normalize_hold_pose_name(name: str) -> str:
        value = name.strip()
        if value in ('grasp_hold', 'hold', 'place'):
            return 'place_d'
        return value

    def _get_yolo_detector(self) -> _LocalYoloDetector:
        if self._yolo_detector is None:
            self.get_logger().info('Initializing local YOLO detector for grasp flow')
            self._yolo_detector = _LocalYoloDetector(**self._yolo_detector_config)
        return self._yolo_detector

    def _close_yolo_detector(self) -> None:
        if self._yolo_detector is None:
            return
        try:
            self._yolo_detector.close()
        finally:
            self._yolo_detector = None

    def _wait_for_arm_pose(self, timeout_sec: float = 3.0) -> list[float]:
        deadline = time.monotonic() + float(timeout_sec)
        while time.monotonic() < deadline:
            if self.latest_arm_pose is not None:
                return self.latest_arm_pose
            time.sleep(0.05)
        raise TimeoutError('timed out waiting for /arm_pose feedback')

    def _call_yolo_detection(self) -> dict:
        self.get_logger().info('Calling local YOLO detection...')
        response = self._get_yolo_detector().detect_once()
        self.get_logger().info('YOLO detection succeeded')
        self.get_logger().info(f'YOLO raw response: {json.dumps(response, ensure_ascii=False)}')
        return response

    def _extract_detection(self, response: dict) -> dict:
        if 'best_detection' in response and isinstance(response['best_detection'], dict):
            return response['best_detection']
        return response

    def _compute_grasp_poses(
        self,
        detection: dict,
    ) -> tuple[list[float], list[float]]:
        arm_current_pose = self._wait_for_arm_pose(timeout_sec=3.0)

        class_name = detection.get('class_name')
        confidence = detection.get('confidence')
        depth = float(detection.get('depth', 0.0))
        center_px = detection.get('center_px')

        if not isinstance(center_px, (list, tuple)) or len(center_px) != 2:
            raise ValueError('invalid detection center_px')
        if depth <= 0.0:
            raise ValueError('invalid detection depth')

        cx = float(center_px[0])
        cy = float(center_px[1])

        self.get_logger().info(
            f'Detected target: {class_name} ({confidence}) at ({cx:.1f}, {cy:.1f}), '
            f'depth={depth:.3f} m'
        )

        pt_cam = pixel_to_camera(cx, cy, depth, self.cam_intrinsics)
        RT_obj2cam = np.identity(4)
        RT_obj2cam[:3, 3] = np.asarray(pt_cam, dtype=float) * 1000.0

        RT_cam2gri = self.T_cam2gripper.copy()
        RT_cam2gri[:3, 3] *= 1000.0

        RT_gripper2base = Cartesian2Homogeneous(arm_current_pose)
        RT_gripper2base[:3, 3] *= 1000.0

        RT_obj2base = RT_gripper2base.dot(RT_cam2gri.dot(RT_obj2cam))
        target_xyz = RT_obj2base[:3, 3].astype(float)
        target_xyz[2] -= self.grasp_down_mm

        approach_xyz = target_xyz.copy()
        approach_xyz[2] += self.approach_lift_mm

        return (
            [float(approach_xyz[0]), float(approach_xyz[1]), float(approach_xyz[2]), -180.0, 0.0, 0.0],
            [float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]), -180.0, 0.0, 0.0],
        )

    def _execute_grasp(self, detection: dict) -> None:
        approach_pose, grasp_pose = self._compute_grasp_poses(detection)

        self.get_logger().info(
            'Moving to pre-grasp pose: '
            f'x={approach_pose[0]:.1f}, y={approach_pose[1]:.1f}, z={approach_pose[2]:.1f}'
        )
        if not self.xarm.move_arm_to_pose(*approach_pose, timeout_sec=self.move_timeout_sec):
            raise RuntimeError('failed to move to pre-grasp pose')

        self.get_logger().info(
            'Descending to grasp pose: '
            f'x={grasp_pose[0]:.1f}, y={grasp_pose[1]:.1f}, z={grasp_pose[2]:.1f}'
        )
        if not self.xarm.move_arm_to_pose(*grasp_pose, timeout_sec=self.move_timeout_sec):
            raise RuntimeError('failed to move to grasp pose')

        if not self.xarm.close_gripper(timeout_sec=8.0):
            raise RuntimeError('failed to close gripper')

        lift_pose = grasp_pose.copy()
        lift_pose[2] += self.post_grasp_lift_mm
        self.get_logger().info(
            'Lifting after grasp: '
            f'x={lift_pose[0]:.1f}, y={lift_pose[1]:.1f}, z={lift_pose[2]:.1f}'
        )
        if not self.xarm.move_arm_to_pose(*lift_pose, timeout_sec=self.move_timeout_sec):
            raise RuntimeError('failed to lift after grasp')

    def move_arm_to_observe(self, observe_pose_name: str) -> bool:
        """把机械臂移动到观察位。"""
        pose_name = self._normalize_observe_pose_name(observe_pose_name)
        return self.xarm.move_arm_to_target(pose_name, timeout_sec=self.move_timeout_sec)

    def detect_once(self) -> dict:
        """调用 YOLO 进行一次识别。"""
        return self._call_yolo_detection()

    def grasp_from_detection(self, detection: dict, observe_pose_name: str | None = None) -> bool:
        """把识别结果转换为机械臂抓取动作并执行。"""
        del observe_pose_name
        self._execute_grasp(self._extract_detection(detection))
        return True

    def move_arm_to_hold(self, hold_pose_name: str) -> bool:
        pose_name = self._normalize_hold_pose_name(hold_pose_name)
        return self.xarm.move_arm_to_target(pose_name, timeout_sec=self.move_timeout_sec)

    def run_grasp(
        self,
        observe_pose_name: str,
        hold_pose_name: str | None = None,
    ) -> GraspResult:
        """
        单点单抓主流程。

        流程：
        1. 移动到观察位
        2. 一次或少量重试做识别
        3. 将识别结果转换为抓取位姿并执行抓取
        4. 抓取后移动到保持位
        """
        observe_pose_name = self._normalize_observe_pose_name(observe_pose_name)
        hold_pose_name = self._normalize_hold_pose_name(
            hold_pose_name or self.default_hold_pose_name
        )

        self.get_logger().info(
            f'Start single grasp flow: observe_pose={observe_pose_name}, '
            f'hold_pose={hold_pose_name}'
        )

        detection: dict | None = None
        stage = 'move_observe'
        moved_to_hold = False

        try:
            stage = 'move_observe'
            if not self.move_arm_to_observe(observe_pose_name):
                raise RuntimeError(f'failed to move to observe pose: {observe_pose_name}')

            stage = 'detect'
            self.get_logger().info('Preparing gripper for detection...')
            if not self.xarm.prepare_gripper(timeout_sec=self.gripper_prepare_timeout_sec):
                self.get_logger().warn(
                    'failed to prepare gripper before detection, '
                    'continue detection with current gripper state'
                )

            last_error: Exception | None = None
            self._get_yolo_detector()
            for attempt in range(1, self.max_detection_retries + 1):
                self.get_logger().info(
                    f'Running YOLO detection, attempt {attempt}/{self.max_detection_retries}, '
                    f'min_conf={self.min_detection_confidence:.2f}'
                )
                try:
                    response = self.detect_once()
                    candidate_detection = self._extract_detection(response)
                    confidence = float(candidate_detection.get('confidence', 0.0))
                    class_name = candidate_detection.get('class_name', 'unknown')
                    self.get_logger().info(
                        f'YOLO candidate: class={class_name}, '
                        f'confidence={confidence:.4f}, '
                        f'threshold={self.min_detection_confidence:.4f}, '
                        f'votes={candidate_detection.get("vote_count", "?")}/'
                        f'{candidate_detection.get("vote_total", "?")}, '
                        f'vote_avg_conf='
                        f'{candidate_detection.get("vote_avg_confidence", "?")}'
                    )
                    if confidence < self.min_detection_confidence:
                        self.get_logger().warn(
                            'YOLO confidence below threshold: '
                            f'{confidence:.4f} < {self.min_detection_confidence:.4f}, '
                            'retrying detection without moving arm'
                        )
                        last_error = RuntimeError(
                            'detection confidence below threshold'
                        )
                        if attempt >= self.max_detection_retries:
                            detection = None
                            break
                        time.sleep(0.5)
                        continue
                    detection = candidate_detection
                    break
                except Exception as exc:  # noqa: BLE001
                    last_error = exc
                    self.get_logger().warn(f'YOLO detection attempt failed: {exc}')
                    if attempt >= self.max_detection_retries:
                        raise
                    time.sleep(0.5)

            if detection is None:
                raise RuntimeError(f'YOLO detection returned no result: {last_error}')

            stage = 'grasp'
            self._execute_grasp(detection)

            stage = 'move_hold'
            self.get_logger().info(f'Moving arm to hold pose: {hold_pose_name}')
            if not self.move_arm_to_hold(hold_pose_name):
                raise RuntimeError(f'failed to move to hold pose: {hold_pose_name}')
            moved_to_hold = True

            self.get_logger().info('Single grasp flow completed successfully')
            return GraspResult(
                success=True,
                observe_pose_name=observe_pose_name,
                hold_pose_name=hold_pose_name,
                detection=detection,
                stage='done',
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Single grasp flow failed: {exc}')
            return GraspResult(
                success=False,
                observe_pose_name=observe_pose_name,
                hold_pose_name=hold_pose_name,
                detection=detection,
                stage=stage,
                error_message=str(exc),
            )
        finally:
            if not moved_to_hold:
                try:
                    self.get_logger().info(
                        f'Best-effort move to hold pose after grasp flow: {hold_pose_name}'
                    )
                    self.move_arm_to_hold(hold_pose_name)
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warn(f'Failed to move to hold pose: {exc}')


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Run a single grasp flow.',
        allow_abbrev=False,
    )
    parser.add_argument(
        '--observe-pose',
        default='observe_d',
        help='named arm pose used as the observe pose, e.g. observe_d',
    )
    parser.add_argument(
        '--hold-pose',
        default='place_d',
        help='named arm pose after grasp completes',
    )
    parser.add_argument(
        '--camera-config-file',
        default=_default_camera_config_file(),
        help='path to camera_config.yaml',
    )
    parser.add_argument(
        '--arm-pose-file',
        default=os.path.join(
            get_package_share_directory('mission'),
            'config',
            'arm_pose.yaml',
        ),
        help='path to arm_pose.yaml',
    )
    parser.add_argument(
        '--yolo-timeout-sec',
        type=float,
        default=10.0,
        help='YOLO service wait timeout',
    )
    parser.add_argument(
        '--move-timeout-sec',
        type=float,
        default=60.0,
        help='timeout for named arm pose movement',
    )
    parser.add_argument(
        '--grasp-timeout-sec',
        type=float,
        default=120.0,
        help='timeout for grasp completion',
    )
    parser.add_argument(
        '--max-detection-retries',
        type=int,
        default=2,
        help='retry count for YOLO detection',
    )
    parser.add_argument(
        '--yolo-warmup-frames',
        type=int,
        default=10,
        help='number of fresh camera frames to discard before YOLO detection',
    )
    parser.add_argument(
        '--yolo-vote-frames',
        type=int,
        default=5,
        help='number of detected frames used for YOLO class voting',
    )
    parser.add_argument(
        '--yolo-min-class-votes',
        type=int,
        default=3,
        help='minimum same-class votes required to accept YOLO detection',
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args, _ = _build_parser().parse_known_args(argv)

    rclpy.init(args=[])
    node = GraspTask(
        camera_config_file=args.camera_config_file,
        arm_pose_file=args.arm_pose_file,
        yolo_timeout_sec=args.yolo_timeout_sec,
        move_timeout_sec=args.move_timeout_sec,
        grasp_timeout_sec=args.grasp_timeout_sec,
        max_detection_retries=args.max_detection_retries,
        yolo_warmup_frames=args.yolo_warmup_frames,
        yolo_vote_frames=args.yolo_vote_frames,
        yolo_min_class_votes=args.yolo_min_class_votes,
    )

    try:
        result = node.run_grasp(args.observe_pose, hold_pose_name=args.hold_pose)
        return 0 if result.success else 1
    except KeyboardInterrupt:
        return 0
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
