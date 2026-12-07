from unittest.mock import MagicMock, call

from xarm_control.xarm_ros_wrapper import Xarm6


def make_arm(state=4, queued=0, error=31):
    sdk = MagicMock()
    sdk.get_state.side_effect = [(0, state), (0, 0)]
    sdk.get_err_warn_code.side_effect = [(0, [error, 0]), (0, [0, 0])]
    sdk.get_cmdnum.return_value = (0, queued)
    sdk.clean_error.return_value = 0
    sdk.clean_warn.return_value = 0
    sdk.motion_enable.return_value = 0
    sdk.set_mode.return_value = 0
    sdk.set_state.return_value = 0
    arm = Xarm6.__new__(Xarm6)
    arm.arm = sdk
    return arm, sdk


def test_clears_error_and_restores_motion_without_move():
    arm, sdk = make_arm()
    success, message = arm.clear_error()
    assert success
    assert "'error': 31" in message
    assert "'error': 0" in message
    sdk.assert_has_calls([
        call.clean_error(), call.clean_warn(), call.motion_enable(enable=True),
        call.set_mode(0), call.set_state(0),
    ], any_order=False)
    sdk.set_position.assert_not_called()
    sdk.reset.assert_not_called()


def test_refuses_when_commands_are_queued():
    arm, sdk = make_arm(queued=1)
    success, message = arm.clear_error()
    assert not success
    assert 'queue not empty' in message
    sdk.clean_error.assert_not_called()
    sdk.set_state.assert_not_called()


def test_sdk_failure_stops_recovery():
    arm, sdk = make_arm()
    sdk.clean_error.return_value = 1
    success, message = arm.clear_error()
    assert not success
    assert 'clean_error failed' in message
    sdk.motion_enable.assert_not_called()
    sdk.set_state.assert_not_called()
