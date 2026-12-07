import sys
import time
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from arm_control.configuration import load_config
from arm_control.sdk_backend import SDKBackend
from arm_sdk.connection_lock import ControllerLock
from arm_control.enable_operation import EnableCancelled, EnableOperation


def test_sdk_units_duration_startup_and_clear(monkeypatch):
    arm = MagicMock()
    arm.get_version.return_value = (0, 'v1.9.0')
    arm.connected, arm.mode = True, 5
    arm.tcp_offset = [0]*6
    arm.tcp_load = [0.82, [0, 0, 0]]
    arm.vc_set_cartesian_velocity.return_value = 0
    arm.clean_error.return_value = arm.clean_warn.return_value = 0
    monkeypatch.setitem(sys.modules, 'xarm.version', SimpleNamespace(__version__='1.13.16'))
    monkeypatch.setitem(sys.modules, 'xarm.wrapper', SimpleNamespace(XArmAPI=lambda *a, **kw: arm))
    config = load_config()
    config['xarm_ip'] = 'test-sdk-no-network'
    backend = SDKBackend(config)
    try:
        arm.motion_enable.assert_not_called()
        arm.set_position.assert_not_called()
        arm.set_tcp_offset.assert_not_called()
        arm.set_tcp_load.assert_not_called()
        backend.velocity([0.01, -0.02, 0, 0.1, 0, 0])
        arm.vc_set_cartesian_velocity.assert_called_once_with(
            [10, -20, 0, 0.1, 0, 0], is_radian=True, is_tool_coord=False, duration=0.15)
        backend.clear_error()
        arm.clean_error.assert_called_once()
        arm.set_state.assert_not_called()
        arm.motion_enable.assert_not_called()
        with pytest.raises(RuntimeError, match='Waiting'):
            backend.snapshot()
        data = dict(joints=[0]*6, cartesian=[200, 0, 300, 0, 0, 0],
                    error_code=0, warn_code=0, state=0, cmdnum=0)
        backend._on_report(data)
        first = backend.snapshot()['received']
        time.sleep(0.001)
        data['joints'] = [float('nan')]*6
        backend._on_report(data)
        assert backend.snapshot()['received'] == first
    finally:
        backend.close()
    arm.disconnect.assert_called_once()


def test_connection_lock_refuses_duplicate_and_releases():
    first = ControllerLock('test-lock-no-hardware')
    try:
        with pytest.raises(RuntimeError, match='Another local driver'):
            ControllerLock('test-lock-no-hardware')
    finally:
        first.close()
    second = ControllerLock('test-lock-no-hardware')
    second.close()


def enable_backend():
    backend = SDKBackend.__new__(SDKBackend)
    backend.config = load_config()
    backend.arm = MagicMock()
    backend.arm.motion_enable.return_value = 0
    backend.arm.set_mode.return_value = 0
    backend.arm.set_state.return_value = 0
    backend.snapshot = lambda: dict(connected=True, received=time.monotonic(),
                                    mode=5, state=1, error=0, queued=0)
    return backend


@pytest.mark.parametrize('state', [0, 1, 2])
def test_enable_accepts_fresh_velocity_mode_feedback(state):
    backend = enable_backend()
    backend.snapshot = lambda: dict(connected=True, received=time.monotonic(),
                                    mode=5, state=state, error=0, queued=0)
    backend.enable(threading.Event())
    backend.arm.set_state.assert_called_once_with(0)


@pytest.mark.parametrize('cancel_after', ['before', 'motion_enable', 'set_mode', 'set_state'])
def test_enable_cancellation_skips_remaining_sdk_steps(cancel_after):
    backend = enable_backend()
    cancel = threading.Event()
    if cancel_after == 'before':
        cancel.set()
    else:
        def complete(*args, **kwargs):
            cancel.set()
            return 0
        getattr(backend.arm, cancel_after).side_effect = complete
    with pytest.raises(EnableCancelled):
        backend.enable(cancel)
    if cancel_after == 'before':
        backend.arm.motion_enable.assert_not_called()
    if cancel_after in ('before', 'motion_enable'):
        backend.arm.set_mode.assert_not_called()
    if cancel_after != 'set_state':
        backend.arm.set_state.assert_not_called()


@pytest.mark.parametrize('change', [dict(error=31), dict(connected=False), dict(received=0)])
def test_enable_rejects_faulty_feedback(change):
    backend = enable_backend()
    backend.snapshot = lambda: dict(dict(connected=True, received=time.monotonic(),
                                         mode=5, state=1, error=0, queued=0), **change)
    with pytest.raises(RuntimeError):
        backend.enable(threading.Event())


@pytest.mark.parametrize('change', [dict(received=0), dict(mode=0), dict(state=3),
                                  dict(state=4), dict(queued=1)])
def test_enable_does_not_accept_cached_or_unready_report(monkeypatch, change):
    backend = enable_backend()
    old_report = time.monotonic() - .1
    changes = dict(change)
    if changes.get('received') == 0:
        changes['received'] = old_report  # Fresh enough, but older than set_state(0).
    backend.snapshot = lambda: dict(dict(connected=True, received=time.monotonic(),
                                         mode=5, state=1, error=0, queued=0), **changes)
    cancel = threading.Event()
    monkeypatch.setattr(cancel, 'wait', lambda timeout: cancel.set())
    with pytest.raises(EnableCancelled):
        backend.enable(cancel)


@pytest.mark.parametrize('failed_step', ['motion_enable', 'set_mode', 'set_state'])
def test_sdk_partial_enable_failure_is_followed_by_stop(failed_step):
    backend = enable_backend()
    if failed_step == 'set_state':
        backend.arm.set_state.side_effect = lambda state: 9 if state == 0 else 0
    else:
        getattr(backend.arm, failed_step).return_value = 9
    operation = EnableOperation(backend)
    operation.start()
    operation.join()
    assert not operation.result['ready'] and operation.result['stop_error'] is None
    assert 'SDK code=9' in operation.result['error']
    assert backend.arm.set_state.call_args.args == (4,)


def test_gripper_speed_set_before_target_and_validated_without_hardware():
    backend = SDKBackend.__new__(SDKBackend)
    backend.config = load_config()
    backend.arm = MagicMock()
    for name in ('set_gripper_mode', 'set_gripper_enable', 'set_gripper_speed', 'set_gripper_position'):
        getattr(backend.arm, name).return_value = 0
    backend.gripper(True, speed=450)
    backend.arm.set_gripper_speed.assert_called_once_with(450)
    backend.arm.set_gripper_position.assert_called_once_with(850, wait=False, auto_enable=False)
    names = [call[0] for call in backend.arm.method_calls]
    assert names.index('set_gripper_speed') < names.index('set_gripper_position')
    backend.arm.reset_mock()
    with pytest.raises(ValueError):
        backend.gripper(False, speed=5001)
    assert not backend.arm.method_calls
