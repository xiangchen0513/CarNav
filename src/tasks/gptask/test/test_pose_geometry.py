from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from gptask.grasp_task import GraspTask
from gptask.place_task import PlaceTask


def task_data():
    return SimpleNamespace(
        _wait_for_arm_pose=lambda **kwargs: [100, 200, 300, 0, 0, 0],
        get_logger=lambda: MagicMock(),
        cam_intrinsics=np.eye(3),
        T_cam2gripper=np.eye(4),
        grasp_down_mm=25.0,
        approach_lift_mm=50.0,
        place_forward_offset_mm=50.0,
        place_height_offset_mm=30.0,
        place_approach_lift_mm=60.0,
    )


def test_grasp_pose_geometry():
    approach, grasp = GraspTask._compute_grasp_poses(
        task_data(), {'center_px': [0, 0], 'depth': 0.5})
    assert approach == pytest.approx([100, 200, 825, -180, 0, 0])
    assert grasp == pytest.approx([100, 200, 775, -180, 0, 0])


def test_place_pose_geometry_and_orientation():
    approach, release = PlaceTask._compute_place_poses(
        task_data(), {'center_px': [0, 0], 'depth': 0.5}, 'observe_e')
    assert approach == pytest.approx([150, 200, 890, -180, 0, 90])
    assert release == pytest.approx([150, 200, 830, -180, 0, 90])
