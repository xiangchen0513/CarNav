from types import SimpleNamespace
from unittest.mock import MagicMock, patch
from contextlib import contextmanager
import threading

import numpy as np
from camera_config.loader import load_config

from gptask import g_p_task
from gptask.target_store import load_target, save_target
import pytest


class FakeCamera:
    def __init__(self):
        self.frame = 0
        self.config = load_config()

    def return_data(self):
        self.frame += 1
        return np.zeros((64, 64, 3), dtype=np.uint8), np.ones((64, 64)), self.frame


def _run_preview(keys, task, mode='place', target='meat', marker_classes=None,
                 target_loader=None):
    with patch.object(g_p_task.rclpy, 'ok', return_value=True), \
            patch.object(g_p_task.cv2, 'namedWindow'), \
            patch.object(g_p_task.cv2, 'imshow'), \
            patch.object(g_p_task.cv2, 'destroyWindow'), \
            patch.object(g_p_task.cv2, 'getWindowProperty', return_value=1), \
            patch.object(g_p_task.cv2, 'waitKey', side_effect=keys):
        return g_p_task._preview_and_confirm(
            FakeCamera(), mode, task, target, marker_classes, target_loader)


def test_confirm_uses_current_marker_after_rejection():
    def detect(rgb, depth, frame_id):
        return [{'marker_id': frame_id, 'qr_text': f'aruco_{frame_id}',
                 'bbox': [1, 1, 10, 10], 'depth': 0.4, 'marker_area': 81}]

    task = SimpleNamespace(_detect_markers=detect)
    result = _run_preview([-1] * 5 + [ord('n'), ord('y')], task)
    assert result['marker_id'] == 7


def test_confirm_without_valid_marker_does_not_start_motion():
    def no_marker(rgb, depth, frame_id):
        raise RuntimeError('No ArUco marker detected')

    task = SimpleNamespace(_detect_markers=no_marker)
    assert _run_preview([-1] * 5 + [ord('y'), ord('q')], task) is None


def test_grasp_confirmation_requires_voting_and_current_target():
    class Detector:
        vote_frames = 3
        warmup_frames = 0

        def _predict_frame(self, rgb, depth):
            return [{'class_name': 'meat', 'confidence': 0.9,
                     'bbox': [1, 1, 10, 10], 'depth': 0.4}]

        def _select_voted_detection(self, candidates):
            return candidates[-1]

    task = SimpleNamespace(_get_yolo_detector=lambda: Detector(),
                           min_detection_confidence=0.7)
    result = _run_preview([ord('y'), -1, ord('y')], task, mode='grasp')
    assert result['class_name'] == 'meat'


def test_preview_updates_during_blocking_arm_operation():
    rendered = threading.Event()
    camera = FakeCamera()

    def operation():
        assert rendered.wait(timeout=2)
        return 'completed'

    with patch.object(g_p_task.cv2, 'imshow', side_effect=lambda *args: rendered.set()), \
            patch.object(g_p_task.cv2, 'waitKey', return_value=-1):
        result = g_p_task._run_with_live_preview(camera, 'moving', operation)
    assert result == 'completed'
    assert camera.frame > 0


def _exercise_place(hold_success=True):
    events = []
    arm = MagicMock()
    arm.move_arm_to_target.side_effect = lambda name, **kwargs: (
        events.append(name) or (hold_success if name == 'holditem' else True)
    )
    arm.move_arm_to_pose.return_value = True
    arm.open_gripper.return_value = True
    task = MagicMock()
    task.move_timeout_sec = 60
    task._compute_place_poses.return_value = ([1] * 6, [2] * 6)

    @contextmanager
    def live_camera(config):
        events.append('camera_open')
        try:
            yield FakeCamera()
        finally:
            events.append('camera_close')

    def run_phase(camera, status, action):
        events.append('phase')
        return action()

    with patch('gptask.place_task.PlaceTask', return_value=task), \
            patch.object(g_p_task, '_live_camera', live_camera), \
            patch.object(g_p_task, '_run_with_live_preview', side_effect=run_phase), \
            patch.object(g_p_task, '_preview_and_confirm', return_value={'marker_id': 1}), \
            patch.object(g_p_task, 'load_target', return_value='meat'), \
            patch.object(g_p_task, 'load_marker_classes', return_value={1: 'meat'}), \
            patch.object(g_p_task.time, 'sleep'):
        try:
            g_p_task._run_place(arm, None, None)
        except RuntimeError:
            if hold_success:
                raise
    return events


def test_place_keeps_camera_open_until_after_holditem_and_home():
    assert _exercise_place() == [
        'camera_open', 'phase', 'observe_e', 'phase', 'holditem', 'home', 'camera_close',
    ]


def test_place_does_not_go_home_if_holditem_fails():
    events = _exercise_place(hold_success=False)
    assert 'holditem' in events
    assert 'home' not in events
    assert events[-1] == 'camera_close'


def test_place_prefers_matching_marker_over_larger_mismatch():
    def detect(rgb, depth, frame_id):
        return [
            {'marker_id': 2, 'qr_text': 'aruco_2', 'marker_area': 200,
             'bbox': [1, 1, 10, 10], 'depth': 0.4},
            {'marker_id': 1, 'qr_text': 'aruco_1', 'marker_area': 100,
             'bbox': [15, 1, 25, 10], 'depth': 0.4},
        ]

    task = SimpleNamespace(_detect_markers=detect)
    result = _run_preview([-1] * 5 + [ord('y')], task,
                          marker_classes={1: 'meat', 2: 'vegetable'})
    assert result['marker_id'] == 1
    assert result['target_match'] is True


def test_mismatch_is_still_manually_confirmable():
    def detect(rgb, depth, frame_id):
        return [{'marker_id': 2, 'qr_text': 'aruco_2', 'marker_area': 100,
                 'bbox': [1, 1, 10, 10], 'depth': 0.4}]

    task = SimpleNamespace(_detect_markers=detect)
    result = _run_preview([-1] * 5 + [ord('y')], task,
                          marker_classes={2: 'vegetable'})
    assert result['target_match'] is False


def test_target_change_before_confirmation_uses_new_match():
    def detect(rgb, depth, frame_id):
        return [
            {'marker_id': 1, 'qr_text': 'aruco_1', 'marker_area': 100,
             'bbox': [1, 1, 10, 10], 'depth': 0.4},
            {'marker_id': 4, 'qr_text': 'aruco_4', 'marker_area': 100,
             'bbox': [15, 1, 25, 10], 'depth': 0.4},
        ]

    task = SimpleNamespace(_detect_markers=detect)
    loader = MagicMock(side_effect=['meat'] * 6 + ['drink'] * 3)
    result = _run_preview([-1] * 5 + [ord('y'), ord('y')], task,
                          marker_classes={1: 'meat', 4: 'drink'}, target_loader=loader)
    assert result['marker_id'] == 4
    assert result['target_match'] is True


def test_marker_box_colors_follow_match():
    detections = [
        {'bbox': [1, 1, 10, 10], 'depth': 0.4, 'target_match': True},
        {'bbox': [15, 1, 25, 10], 'depth': 0.4, 'target_match': False},
    ]
    with patch.object(g_p_task.cv2, 'rectangle') as rectangle:
        g_p_task._draw_preview(np.zeros((64, 64, 3), dtype=np.uint8),
                              detections, detections[0], 'status')
    assert rectangle.call_args_list[0].args[3] == (0, 255, 0)
    assert rectangle.call_args_list[1].args[3] == (0, 0, 255)


def test_grasp_records_new_target_only_after_grasp_action(tmp_path):
    path = str(tmp_path / 'target.yaml')
    save_target('fruit', 'manual', path)
    task = MagicMock()
    task.move_arm_to_observe.return_value = True
    task.move_arm_to_hold.return_value = True
    arm = MagicMock()
    arm.prepare_gripper.return_value = True

    def grasp(detection):
        with pytest.raises(ValueError, match='no valid target'):
            load_target(path)

    task.grasp_from_detection.side_effect = grasp

    @contextmanager
    def live_camera(config):
        yield FakeCamera()

    with patch('gptask.grasp_task.GraspTask', return_value=task), \
            patch.object(g_p_task, '_live_camera', live_camera), \
            patch.object(g_p_task, '_run_with_live_preview', side_effect=lambda camera, status, action: action()), \
            patch.object(g_p_task, '_preview_and_confirm', return_value={'class_name': 'meat'}):
        assert g_p_task._run_grasp(arm, None, None, path) == 0
    assert load_target(path) == 'meat'
