from contextlib import contextmanager
from unittest.mock import MagicMock, patch

import pytest

from gptask import gripper


@pytest.mark.parametrize('action,method', [('open', 'open_gripper'),
                                           ('close', 'close_gripper')])
def test_gripper_command_uses_existing_arm_interface(action, method):
    arm = MagicMock()
    getattr(arm, method).return_value = True

    @contextmanager
    def arm_client(path):
        yield arm

    with patch.object(gripper, '_arm_client', arm_client), \
            patch.object(gripper.rclpy, 'init'), \
            patch.object(gripper.rclpy, 'ok', return_value=True), \
            patch.object(gripper.rclpy, 'shutdown'):
        assert gripper._main(action, []) == 0
    getattr(arm, method).assert_called_once_with(timeout_sec=8.0)


def test_gripper_failure_returns_nonzero():
    arm = MagicMock()
    arm.open_gripper.return_value = False

    @contextmanager
    def arm_client(path):
        yield arm

    with patch.object(gripper, '_arm_client', arm_client), \
            patch.object(gripper.rclpy, 'init'), \
            patch.object(gripper.rclpy, 'ok', return_value=True), \
            patch.object(gripper.rclpy, 'shutdown'):
        assert gripper._main('open', []) == 1
