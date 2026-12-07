from __future__ import annotations

import argparse
import os
import threading
import time
from collections import deque
from contextlib import contextmanager

import cv2
import rclpy
from rclpy.executors import SingleThreadedExecutor

from .apps.arm_manager import Xarm6
from .apps.getRealsense import Realsense2Part
from .target_store import ITEM_CLASSES, load_marker_classes, load_target, save_target


WINDOW_NAME = 'Grasp and Place Demo'
MAX_FRAME_AGE_SEC = 1.5


@contextmanager
def _arm_client(arm_pose_file: str | None):
    arm = Xarm6(arm_pose_file=arm_pose_file)
    executor = SingleThreadedExecutor()
    executor.add_node(arm)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield arm
    finally:
        executor.shutdown()
        thread.join(timeout=1.0)
        arm.destroy_node()


def _draw_preview(image, detections: list[dict], selected: dict | None, status: str,
                  controls: str = 'Y: confirm   N: rescan   Q: quit'):
    vis = image.copy()
    for detection in detections:
        x1, y1, x2, y2 = detection['bbox']
        is_selected = detection is selected
        if 'target_match' in detection:
            color = (0, 255, 0) if detection['target_match'] else (0, 0, 255)
        else:
            color = (0, 255, 0) if is_selected else (0, 180, 255)
        name = detection.get('class_name', detection.get('qr_text', 'target'))
        if 'marker_class' in detection:
            name = f"{name} {detection['marker_class']}"
        if is_selected:
            name += ' [selected]'
        confidence = detection.get('confidence')
        label = (f'{name} {float(confidence):.2f}'
                 if confidence is not None and 'marker_id' not in detection else str(name))
        label += f" {detection['depth']:.2f}m"
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        cv2.putText(vis, label, (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 54), (0, 0, 0), -1)
    cv2.putText(vis, status, (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (255, 255, 255), 1)
    cv2.putText(vis, controls, (8, 43),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return vis


@contextmanager
def _live_camera(camera_config_file: str | None):
    with Realsense2Part(camera_config_file=camera_config_file) as camera:
        camera.wait_for_frame()
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        try:
            yield camera
        finally:
            cv2.destroyAllWindows()


def _run_with_live_preview(camera, status: str, action):
    """Run a blocking arm operation while the main thread updates the window."""
    result = []
    errors = []

    def worker():
        try:
            result.append(action())
        except BaseException as exc:  # propagate after the worker has stopped
            errors.append(exc)

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    try:
        while thread.is_alive():
            rgb, _, _ = camera.return_data()
            if rgb is not None:
                cv2.imshow(WINDOW_NAME, _draw_preview(
                    rgb, [], None, status, 'Arm operation in progress; no keyboard stop'))
            cv2.waitKey(20)
    finally:
        # Do not close the camera or destroy the task while its worker is active.
        thread.join()
    if errors:
        raise errors[0]
    return result[0]


def _preview_and_confirm(camera, mode: str, task, target: str | None = None,
                         marker_classes: dict[int, str] | None = None,
                         target_loader=None) -> dict | None:
    """Continuously show fresh frames; only return a currently visible target."""
    detector = task._get_yolo_detector() if mode == 'grasp' else None
    votes = deque(maxlen=detector.vote_frames if detector else 1)
    warmup_remaining = detector.warmup_frames if detector else 5
    last_frame_id = None
    last_frame_time = time.monotonic()
    candidate_time = 0.0
    candidate = None
    camera_timeout_sec = camera.config['capture']['timeout_sec']
    while rclpy.ok():
        rgb, depth, frame_id = camera.return_data()
        now = time.monotonic()
        if rgb is not None and depth is not None and frame_id != last_frame_id:
            last_frame_id = frame_id
            last_frame_time = now
            detections = []
            candidate = None
            if mode == 'place' and target_loader is not None:
                try:
                    target = target_loader()
                except (OSError, ValueError):
                    target = None
            if warmup_remaining:
                warmup_remaining -= 1
                status = 'Camera warming up...'
            elif mode == 'grasp':
                detections = detector._predict_frame(rgb, depth)
                if detections:
                    votes.append(max(detections, key=lambda item: item['confidence']))
                else:
                    votes.clear()
                voted = (detector._select_voted_detection(list(votes))
                         if len(votes) == detector.vote_frames else None)
                if voted is not None:
                    matching = [item for item in detections
                                if item['class_name'] == voted['class_name']
                                and item['confidence'] >= task.min_detection_confidence]
                    if matching:
                        candidate = max(matching, key=lambda item: item['confidence'])
                status = 'Target ready: check and press Y' if candidate else 'Waiting for stable YOLO target...'
            else:
                try:
                    detections = task._detect_markers(rgb, depth, frame_id)
                    for marker in detections:
                        item = (marker_classes or {}).get(marker['marker_id'], 'unknown')
                        marker['marker_class'] = item
                        marker['target_match'] = item == target
                    matching = [marker for marker in detections if marker['target_match']]
                    candidate = max(matching or detections, key=lambda item: item['marker_area'])
                except RuntimeError:
                    pass
                if target is None:
                    status = 'Target unavailable; use changetarget'
                elif candidate:
                    match = 'MATCH' if candidate['target_match'] else 'MISMATCH'
                    status = f"Target: {target} | Selected: {candidate['qr_text']} {match}"
                else:
                    status = f'Target: {target} | Waiting for valid ArUco...'
            candidate_time = now
            cv2.imshow(WINDOW_NAME, _draw_preview(rgb, detections, candidate, status))
        elif now - last_frame_time > camera_timeout_sec:
            raise RuntimeError(f'No new ROS RGB-D frame for {camera_timeout_sec} seconds')

        key = cv2.waitKey(10) & 0xFF
        if key in (ord('q'), ord('Q'), 27):
            return None
        if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
            return None
        if key in (ord('n'), ord('N')):
            votes.clear()
            candidate = None
            print('Result discarded; waiting for a new detection.', flush=True)
        elif key in (ord('y'), ord('Y')):
            if mode == 'place' and target_loader is not None:
                try:
                    current_target = target_loader()
                except (OSError, ValueError):
                    current_target = None
                if current_target is None or current_target != target:
                    candidate = None
                    print('Target changed or unavailable; wait for a new detection.', flush=True)
                    continue
            if candidate is not None and time.monotonic() - candidate_time <= MAX_FRAME_AGE_SEC:
                return dict(candidate)
            print('No fresh valid target; wait for a new detection.', flush=True)
    return None


def _require_display() -> None:
    if not os.environ.get('DISPLAY'):
        raise RuntimeError('DISPLAY is not set; a graphical desktop is required for the preview')


def _run_grasp(arm, camera_config_file: str | None, arm_pose_file: str | None,
               target_file: str | None = None) -> int:
    with _live_camera(camera_config_file) as camera:
        tasks = []
        try:
            def prepare():
                from .grasp_task import GraspTask

                task = GraspTask(xarm=arm, camera_config_file=camera_config_file,
                                 arm_pose_file=arm_pose_file)
                tasks.append(task)
                if not task.move_arm_to_observe('observe_d'):
                    raise RuntimeError('failed to move to observe_d')
                if not arm.prepare_gripper(timeout_sec=task.gripper_prepare_timeout_sec):
                    task.get_logger().warn('Gripper preparation failed; continuing with current opening')
                return task

            task = _run_with_live_preview(camera, 'Preparing grasp and moving to observe_d...', prepare)
            detection = _preview_and_confirm(camera, 'grasp', task)
            if detection is None:
                print('Grasp cancelled.', flush=True)
                return 1
            task.get_logger().info(f'Confirmed grasp target: {detection}')
            item = detection.get('class_name')
            if item not in ITEM_CLASSES:
                raise ValueError(f'unsupported grasp class: {item!r}')

            def execute():
                save_target(None, 'grasp_in_progress', target_file)
                task.grasp_from_detection(detection)
                path = save_target(item, 'grasp', target_file)
                task.get_logger().info(f'Recorded grasp target: {item}, file={path}')
                if not task.move_arm_to_hold('holditem'):
                    raise RuntimeError('failed to move to holditem')

            _run_with_live_preview(camera, 'Grasping and moving to holditem...', execute)
            return 0
        finally:
            for task in tasks:
                task.close()
                task.destroy_node()


def _run_place(arm, camera_config_file: str | None, arm_pose_file: str | None,
               target_file: str | None = None) -> int:
    target = load_target(target_file)
    marker_classes = load_marker_classes()
    print(f'Place target: {target}; marker mapping: {marker_classes}', flush=True)
    with _live_camera(camera_config_file) as camera:
        tasks = []
        try:
            def prepare():
                from .place_task import PlaceTask

                task = PlaceTask(xarm=arm, camera_config_file=camera_config_file,
                                 arm_pose_file=arm_pose_file)
                tasks.append(task)
                if not arm.move_arm_to_target('observe_e', timeout_sec=task.move_timeout_sec):
                    raise RuntimeError('failed to move to observe_e')
                return task

            task = _run_with_live_preview(camera, 'Moving to observe_e...', prepare)
            detection = _preview_and_confirm(
                camera, 'place', task, target, marker_classes,
                target_loader=lambda: load_target(target_file),
            )
            if detection is None:
                print('Place cancelled; gripper remains closed.', flush=True)
                return 1
            task.get_logger().info(f'Confirmed place marker: {detection}')

            def execute():
                approach, release = task._compute_place_poses(detection, observe_pose_name='observe_e')
                task.get_logger().info(f'Place poses: approach={approach}, release={release}')
                if not arm.move_arm_to_pose(*approach, timeout_sec=task.move_timeout_sec):
                    raise RuntimeError('failed to move to vision approach pose')
                if not arm.move_arm_to_pose(*release, timeout_sec=task.move_timeout_sec):
                    raise RuntimeError('failed to move to vision release pose')
                if not arm.open_gripper(timeout_sec=8.0):
                    raise RuntimeError('failed to open gripper')
                time.sleep(0.5)
                if not arm.move_arm_to_target('holditem', timeout_sec=task.move_timeout_sec):
                    raise RuntimeError('failed to move to holditem; home move not attempted')
                if not arm.move_arm_to_target('home', timeout_sec=task.move_timeout_sec):
                    raise RuntimeError('failed to move to home')

            _run_with_live_preview(camera, 'Placing, then moving to holditem and home...', execute)
            return 0
        finally:
            for task in tasks:
                task.close()
                task.destroy_node()


def _main(mode: str, argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=f'Run {mode} demonstration')
    if mode == 'pose':
        parser.add_argument('pose_name', help='pose name in arm_pose.yaml')
    else:
        parser.add_argument('--camera-config-file', default=None,
                            help='shared robot-layer d435.yaml, same file as the camera driver')
        parser.add_argument('--target-file', default=None, help='override target YAML path')
    parser.add_argument('--arm-pose-file', default=None)
    args = parser.parse_args(argv)
    if mode != 'pose':
        _require_display()

    rclpy.init(args=[])
    try:
        with _arm_client(args.arm_pose_file) as arm:
            if mode == 'pose':
                if args.pose_name not in arm.arm_poses:
                    raise ValueError(f'unknown pose {args.pose_name!r}; available: {", ".join(arm.arm_poses)}')
                return 0 if arm.move_arm_to_pose(*arm.arm_poses[args.pose_name]) else 1
            if mode == 'grasp':
                return _run_grasp(arm, args.camera_config_file, args.arm_pose_file, args.target_file)
            return _run_place(arm, args.camera_config_file, args.arm_pose_file, args.target_file)
    except KeyboardInterrupt:
        print('Interrupted.', flush=True)
        return 130
    except Exception as exc:  # noqa: BLE001
        print(f'{mode} failed: {exc}', flush=True)
        return 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def grasp_main() -> int:
    return _main('grasp')


def place_main() -> int:
    return _main('place')


def pose_main() -> int:
    return _main('pose')
