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
from std_srvs.srv import Trigger

try:
    import torch
    from ultralytics import YOLO
except ImportError:  # pragma: no cover - handled at runtime
    torch = None
    YOLO = None

from .getRealsense import Realsense2Part
from .trans_utils import get_depth_at_bbox_center, pixel_to_camera


def _package_asset_path(*parts: str) -> Path:
    return Path(get_package_share_directory('mission'), *parts)


def _default_model_path() -> str:
    env_path = os.environ.get('MISSION_YOLO_MODEL_PATH')
    if env_path:
        return env_path

    package_model = _package_asset_path('assets', 'best.pt')
    if package_model.is_file():
        return str(package_model)

    legacy_model = Path(__file__).resolve().parents[2] / 'assets' / 'best.pt'
    return str(legacy_model)


def _default_classes_file() -> str:
    package_classes = _package_asset_path('assets', 'classes.txt')
    if package_classes.is_file():
        return str(package_classes)

    legacy_classes = Path(__file__).resolve().parents[2] / 'assets' / 'classes.txt'
    return str(legacy_classes)


def _default_camera_config_file() -> str:
    package_config = _package_asset_path('config', 'camera_config.yaml')
    if package_config.is_file():
        return str(package_config)

    legacy_config = Path(__file__).resolve().parents[2] / 'config' / 'camera_config.yaml'
    return str(legacy_config)


def _load_class_names(classes_file: str | None, model_names) -> list[str]:
    if classes_file:
        path = Path(classes_file).expanduser()
        if path.is_file():
            with path.open('r', encoding='utf-8') as f:
                names = [line.strip() for line in f if line.strip()]
            if names:
                return names

    if isinstance(model_names, dict):
        return [str(model_names[i]) for i in sorted(model_names)]
    return [str(name) for name in model_names]


def _load_camera_intrinsics(camera_config_file: str | None = None) -> np.ndarray:
    config_path = Path(
        camera_config_file or _package_asset_path('config', 'camera_config.yaml')
    ).expanduser()
    if not config_path.is_file():
        raise FileNotFoundError(f'camera config file not found: {config_path}')

    with config_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    camera = data.get('camera', {})
    intrinsics = np.asarray(camera.get('intrinsics'), dtype=float)
    if intrinsics.shape != (3, 3):
        raise ValueError(f'invalid intrinsics shape: {intrinsics.shape}')

    return intrinsics.astype(np.float64)


def _to_native(value):
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    return value


class YoloDetectorNode(Node):
    def __init__(
        self,
        model_path: str | None = None,
        classes_file: str | None = None,
        camera_config_file: str | None = None,
        use_cpu: bool = True,
        detect_conf: float = 0.35,
        show_window: bool = False,
    ) -> None:
        super().__init__('yolo_detector_node')

        if YOLO is None or torch is None:
            raise RuntimeError(
                'ultralytics/torch are not installed, cannot start YOLO detector'
            )
        if cv2 is None:
            raise RuntimeError('opencv-python is not installed, cannot start YOLO detector')

        self.detect_conf = float(detect_conf)
        self.show_window = bool(show_window)
        if self.show_window and not os.environ.get('DISPLAY'):
            raise RuntimeError(
                'show_window is enabled but DISPLAY is not set. '
                'Use ssh -X / ssh -Y or run on a desktop session.'
            )
        self.device = torch.device('cuda:0') if (not use_cpu and torch.cuda.is_available()) else torch.device('cpu')

        self.camera_config_file = camera_config_file
        self.cam_intrinsics = _load_camera_intrinsics(self.camera_config_file)
        self.camera: Realsense2Part | None = None

        self.model_path = model_path or _default_model_path()
        self.classes_file = classes_file or _default_classes_file()
        self.get_logger().info(f'loading model: {self.model_path}')
        self.model = YOLO(self.model_path)
        self.class_names = _load_class_names(self.classes_file, self.model.names)
        self.get_logger().info(f'class names: {self.class_names}')
        self.get_logger().info('model load succeed, preheating model')
        dummy = np.zeros((640, 480, 3), dtype=np.uint8)
        _ = self.model.predict(source=dummy, device=self.device, verbose=False)
        self.get_logger().info('Model preheating completed')

        self.rgb_image = None
        self.depth_image = None
        self.last_preview_frame = None
        self.srv = self.create_service(Trigger, '/run_yolo_detection', self.start_detect)
        self.preview_timer = None
        if self.show_window:
            self.camera = self._open_camera()
            self.preview_timer = self.create_timer(0.03, self.update_preview)
        self.get_logger().info('YOLO detector is ready')

    def _open_camera(self) -> Realsense2Part:
        self.get_logger().info('Opening RealSense camera for YOLO detection')
        return Realsense2Part(
            is_colormap=False,
            is_filter=False,
            is_fps=False,
            camera_config_file=self.camera_config_file,
        )

    def _wait_for_frame(self, camera: Realsense2Part, timeout_sec: float = 2.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rgb_image, depth_image, frame_id = camera.return_data()
            if rgb_image is not None and depth_image is not None:
                return rgb_image, depth_image, frame_id
            time.sleep(0.05)
        raise RuntimeError('Camera data is not ready')

    def update_preview(self) -> None:
        if not self.show_window or self.camera is None:
            return

        rgb_image, _, frame_id = self.camera.return_data()
        if rgb_image is None:
            frame = np.zeros((360, 900, 3), dtype=np.uint8)
            cv2.putText(
                frame,
                'Waiting for RealSense image...',
                (30, 80),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.9,
                (0, 255, 255),
                2,
            )
            cv2.imshow('YOLO Preview', frame)
            cv2.waitKey(1)
            return

        frame = rgb_image.copy()
        cv2.putText(
            frame,
            f'Frame ID: {frame_id}',
            (20, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )
        cv2.putText(
            frame,
            f'Conf threshold: {self.detect_conf:.2f}',
            (20, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
        )
        self.last_preview_frame = frame
        cv2.imshow('YOLO Preview', frame)
        cv2.waitKey(1)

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
        # 开启相机并且启用预览时，复用相机对象
        if self.show_window and self.camera is not None:
            camera = self.camera
            self.rgb_image, self.depth_image, frame_id = self._wait_for_frame(camera)
            if self.rgb_image is None or self.depth_image is None:
                raise RuntimeError('Invalid image data')

            results = self.model.predict(
                source=self.rgb_image,
                conf=self.detect_conf,
                imgsz=640,
                device=self.device,
                verbose=False,
            )[0]
            boxes = results.boxes
            if boxes is None or len(boxes) == 0:
                raise RuntimeError(f'Target not detected at conf={self.detect_conf:.2f}')

            detections: list[dict] = []
            for idx in range(len(boxes)):
                xyxy = boxes.xyxy[idx].cpu().numpy().astype(int).tolist()
                class_id = int(boxes.cls[idx].cpu().item())
                confidence = float(boxes.conf[idx].cpu().item())
                detection = self._build_detection(class_id, confidence, xyxy, self.depth_image)
                if detection:
                    detections.append(detection)

            if not detections:
                raise RuntimeError('Detected objects have no valid depth')

            best_detection = max(detections, key=lambda item: item['confidence'])

            if self.show_window:
                vis = self.rgb_image.copy()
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

            payload = {
                'frame_id': int(frame_id),
                'detections': detections,
                'best_detection': best_detection,
                'class_name': best_detection['class_name'],
                'confidence': best_detection['confidence'],
                'depth': best_detection['depth'],
                'center_px': best_detection['center_px'],
                'bbox': best_detection['bbox'],
                'position_m': best_detection['position_m'],
            }
            return payload

        with self._open_camera() as camera:
            self.rgb_image, self.depth_image, frame_id = self._wait_for_frame(camera)
            if self.rgb_image is None or self.depth_image is None:
                raise RuntimeError('Invalid image data')

            results = self.model.predict(
                source=self.rgb_image,
                conf=self.detect_conf,
                imgsz=640,
                device=self.device,
                verbose=False,
            )[0]
            boxes = results.boxes
            if boxes is None or len(boxes) == 0:
                raise RuntimeError(f'Target not detected at conf={self.detect_conf:.2f}')

            detections: list[dict] = []
            for idx in range(len(boxes)):
                xyxy = boxes.xyxy[idx].cpu().numpy().astype(int).tolist()
                class_id = int(boxes.cls[idx].cpu().item())
                confidence = float(boxes.conf[idx].cpu().item())
                detection = self._build_detection(class_id, confidence, xyxy, self.depth_image)
                if detection:
                    detections.append(detection)

            if not detections:
                raise RuntimeError('Detected objects have no valid depth')

            best_detection = max(detections, key=lambda item: item['confidence'])

            if self.show_window:
                vis = self.rgb_image.copy()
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

            payload = {
                'frame_id': int(frame_id),
                'detections': detections,
                'best_detection': best_detection,
                'class_name': best_detection['class_name'],
                'confidence': best_detection['confidence'],
                'depth': best_detection['depth'],
                'center_px': best_detection['center_px'],
                'bbox': best_detection['bbox'],
                'position_m': best_detection['position_m'],
            }
            return payload

    def start_detect(self, request, response):
        try:
            result = self.detect_once()
            response.success = True
            response.message = json.dumps(_to_native(result), ensure_ascii=False)
            self.get_logger().info(response.message)
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().warn(response.message)
        return response

    def destroy_node(self):
        if self.camera is not None:
            try:
                self.camera.close()
            except Exception:
                pass
        if self.show_window:
            cv2.destroyAllWindows()
        super().destroy_node()


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Run the YOLO detection service node.',
        allow_abbrev=False,
    )
    parser.add_argument('--model-path', default=_default_model_path())
    parser.add_argument('--classes-file', default=_default_classes_file())
    parser.add_argument('--use-cpu', action='store_true', default=True)
    parser.add_argument('--use-gpu', action='store_false', dest='use_cpu')
    parser.add_argument('--detect-conf', type=float, default=0.35)
    show_group = parser.add_mutually_exclusive_group()
    show_group.add_argument('--show-window', dest='show_window', action='store_true')
    show_group.add_argument('--no-show-window', dest='show_window', action='store_false')
    parser.set_defaults(show_window=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    args, _ = _build_parser().parse_known_args(argv)

    rclpy.init(args=[])
    node = YoloDetectorNode(
        model_path=args.model_path,
        classes_file=args.classes_file,
        camera_config_file=_default_camera_config_file(),
        use_cpu=args.use_cpu,
        detect_conf=args.detect_conf,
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
