import copy
import uuid

import pytest

from arm_control.configuration import load_config
from arm_control.motion_guard import MotionGuard, Rejected


class Backend:
    def __init__(self, clock):
        self.clock = clock
        self.calls = []
        self.state = dict(connected=True, error=0, warning=0, state=4, mode=0, queued=0,
                          stationary=True, pose_mm_rad=[200, 0, 300, 0, 0, 0], joints=[0]*6)
        self.age = 0

    def snapshot(self):
        return dict(self.state, received=self.clock()-self.age)

    def enable(self, cancel):
        self.calls.append('enable')
        self.state.update(mode=5, state=0)

    def velocity(self, vector):
        self.calls.append(('velocity', vector))

    def stop(self):
        self.calls.append('stop')
        self.state['state'] = 4

    def clear_error(self):
        self.calls.append('clear')
        self.state['error'] = 0

    def gripper(self, opening, speed=None):
        self.gripper_speed = speed
        self.calls.append(('gripper', opening))


@pytest.fixture
def rig():
    now = [10.0]
    config = load_config()
    config['allow_motion'] = True
    backend = Backend(lambda: now[0])
    outputs = []
    guard = MotionGuard(backend, config, outputs.append, lambda: now[0])
    session = str(uuid.uuid4())
    sequence = [0]

    def send(action, **kwargs):
        sequence[0] += 1
        command = dict(session=session, seq=sequence[0], sent_at=now[0], action=action, **kwargs)
        guard.command(command)
        return command

    return guard, backend, outputs, now, send


def start(rig, mobile=False):
    guard, backend, outputs, now, send = rig
    send('claim', mobile=mobile)
    send('enable')
    guard.enable_operation.join()
    guard.poll_enable()
    return guard, backend, outputs, now, send


def test_velocity_diagnostics_distinguish_accepted_failed_and_stopped(rig):
    guard, backend, _, _, send = start(rig)
    assert guard.status()['diagnostics']['last_velocity'] is None
    send('jog', arm=[.01, 0, 0, 0, 0, 0], base=[0]*3)
    guard.tick()
    diagnostic = guard.status()['diagnostics']
    assert diagnostic['requested_arm'][0] == .01
    assert diagnostic['velocity_count'] == 1
    assert diagnostic['last_velocity']['result'] == 'accepted'

    def fail(values):
        raise RuntimeError('cartesian velocity failed: SDK code=9')

    backend.velocity = fail
    guard.tick()
    diagnostic = guard.status()['diagnostics']
    assert not guard.enabled and backend.calls[-1] == 'stop'
    assert diagnostic['velocity_count'] == 1
    assert diagnostic['requested_arm'] == [0]*6
    assert diagnostic['last_velocity']['arm'][0] == .01
    assert 'SDK code=9' in diagnostic['last_velocity']['result']
    guard.tick()
    assert guard.status()['diagnostics']['last_velocity'] == diagnostic['last_velocity']


def test_read_only_startup_and_permission_gate(rig):
    guard, backend, _, _, send = rig
    guard.tick()
    assert not backend.calls
    guard.config['allow_motion'] = False
    send('claim', mobile=False)
    with pytest.raises(Rejected, match='allow_motion'):
        send('enable')
    assert not backend.calls


def test_velocity_norm_and_single_arm_never_publishes_base(rig):
    guard, backend, outputs, _, send = start(rig)
    send('jog', arm=[10, 10, 0, 10, 10, 0], base=[0]*3)
    guard.tick()
    assert sum(v*v for v in guard.arm[:3]) == pytest.approx(0.10**2)
    assert sum(v*v for v in guard.arm[3:]) == pytest.approx(guard.config['angular_speed_rad_s']**2)
    guard.disarm('stop')
    assert outputs == []


def test_timeout_stops_both_and_old_client_cannot_resume(rig):
    guard, backend, outputs, now, send = start(rig, True)
    send('jog', arm=[0.01, 0, 0, 0, 0, 0], base=[0.1, 0, 0])
    guard.tick()
    assert outputs[-1][0] == 0.1
    now[0] += 0.26
    with pytest.raises(Rejected, match='lease'):
        send('jog', arm=[0.01]*6, base=[0]*3)
    assert not guard.enabled and guard.owner is None
    assert outputs[-1] == [0]*3 and backend.calls[-1] == 'stop'


@pytest.mark.parametrize('fault', ['expiry', 'competitor', 'feedback', 'release'])
def test_separate_stops_and_base_only_failsafe(rig, fault):
    guard, backend, outputs, now, send = start(rig, True)
    arm, base = [.01, 0, 0, 0, 0, 0], [.1, 0, 0]
    send('jog', arm=arm, base=base)
    send('base_stop')
    guard.tick()
    assert outputs[-1] == [0]*3 and backend.calls[-1] == ('velocity', arm)
    send('jog', arm=arm, base=base)
    guard.tick()
    outputs.clear()
    send('arm_stop')
    guard.tick()
    assert outputs == [base] and backend.calls[-1] == 'stop'
    assert guard.base_only and not guard.enabled
    with pytest.raises(Rejected):
        send('open')
    with pytest.raises(Rejected):
        send('jog', arm=arm, base=base)
    send('jog', arm=[0]*6, base=base)
    if fault == 'expiry':
        now[0] += .3
    elif fault == 'feedback':
        backend.age = 1
    elif fault == 'release':
        send('release')
    guard.tick(other_base_publishers=fault == 'competitor')
    assert outputs[-1] == [0]*3 and not guard.base_only and not guard.enabled


def test_arm_stop_never_grants_base_permission_or_masks_stop_failure(rig):
    guard, backend, outputs, _, send = rig
    send('claim', mobile=True)
    send('arm_stop')
    assert not guard.base_only and not outputs
    send('enable')
    guard.enable_operation.join()
    guard.poll_enable()
    def fail():
        raise RuntimeError('stop failed')
    backend.stop = fail
    send('arm_stop')
    assert not guard.base_only and not guard.stop_ok and outputs[-1] == [0]*3


@pytest.mark.parametrize('bad', [[float('nan')]*6, [float('inf')]*6, [True]*6, [1]*5, 'bad'])
def test_invalid_input_does_not_refresh_lease(rig, bad):
    guard, _, _, now, send = start(rig)
    last = guard.last_input
    now[0] += 0.1
    with pytest.raises(Rejected):
        send('jog', arm=bad, base=[0]*3)
    assert not guard.enabled
    assert guard.last_input == last
    now[0] += 0.2
    guard.tick()
    assert not guard.enabled


def test_num5_rejects_motion_and_never_stops_as_alternate_key(rig):
    guard, backend, _, _, send = start(rig)
    send('jog', arm=[0.01, 0, 0, 0, 0, 0], base=[0]*3)
    count = len(backend.calls)
    with pytest.raises(Rejected, match='clear-error only'):
        send('clear_error')
    assert len(backend.calls) == count
    assert guard.enabled


def test_num5_clears_only_and_stays_disarmed(rig):
    guard, backend, _, _, send = rig
    backend.state['error'] = 23
    send('claim', mobile=False)
    send('clear_error')
    assert backend.calls == ['clear']
    assert not guard.enabled and backend.state['state'] == 4


@pytest.mark.parametrize('change', [dict(stationary=False), dict(queued=1), dict(state=1), dict(state=3)])
def test_enable_and_recovery_require_stopped_feedback(rig, change):
    guard, backend, _, _, send = rig
    send('claim', mobile=False)
    backend.state.update(change)
    for action in ('enable', 'clear_error'):
        with pytest.raises(Rejected):
            send(action)
    assert not backend.calls


def test_stale_feedback_fault_latches_until_enable(rig):
    guard, backend, _, _, send = start(rig)
    backend.age = 1
    guard.tick()
    assert not guard.enabled
    backend.age = 0
    send('jog', arm=[0]*6, base=[0]*3)
    guard.tick()
    assert backend.calls[-1] == 'stop'


def test_mode_change_or_error_stops(rig):
    guard, backend, _, _, send = start(rig)
    backend.state['mode'] = 0
    guard.tick()
    assert not guard.enabled
    assert backend.calls[-1] == 'stop'


def test_queue_and_competing_publishers_stop(rig):
    guard, backend, outputs, _, send = start(rig, True)
    guard.tick(other_base_publishers=True)
    assert not guard.enabled and outputs[-1] == [0]*3


def test_replay_and_wrong_owner_rejected(rig):
    guard, _, _, _, send = start(rig)
    packet = send('jog', arm=[0]*6, base=[0]*3)
    with pytest.raises(Rejected, match='out-of-order'):
        guard.command(packet)
    packet = copy.deepcopy(packet)
    packet['session'] = str(uuid.uuid4())
    with pytest.raises(Rejected, match='lease'):
        guard.command(packet)


def test_workspace_predictive_guard(rig):
    guard, backend, _, _, send = start(rig)
    guard.config.update(workspace_min_m=[0, -1, 0], workspace_max_m=[0.201, 1, 1])
    send('jog', arm=[0.02, 0, 0, 0, 0, 0], base=[0]*3)
    guard.tick()
    assert not guard.enabled and backend.calls[-1] == 'stop'


def test_gripper_uses_edge_command_not_tick(rig):
    guard, backend, _, _, send = start(rig)
    packet = send('close')
    guard.tick()
    guard.tick()
    with pytest.raises(Rejected):
        guard.command(packet)
    assert backend.calls.count(('gripper', False)) == 1


def test_partial_enable_failure_attempts_stop(rig):
    guard, backend, _, _, send = rig
    send('claim', mobile=False)

    def failure(cancel):
        raise RuntimeError('partly enabled')

    backend.enable = failure
    send('enable')
    guard.enable_operation.join()
    guard.poll_enable()
    assert backend.calls[-1] == 'stop'
    assert not guard.enabled
    assert 'partly enabled' in guard.message


def test_shutdown_still_stops_sdk_if_ros_publisher_fails(rig):
    guard, backend, _, _, _ = start(rig, True)

    def broken(_):
        raise RuntimeError('ROS context is closed')

    guard.publish_base = broken
    guard.disarm('shutdown', release=True)
    assert backend.calls[-1] == 'stop'
    assert not guard.enabled and guard.owner is None and not guard.stop_ok


def test_state5_explicit_enable_prepares_stop_before_enabling(rig):
    guard, backend, _, _, send = rig
    backend.state['state'] = 5
    send('claim', mobile=False)
    with pytest.raises(Rejected, match='No controller error/warning'):
        send('clear_error')
    assert not backend.calls
    send('enable')
    guard.enable_operation.join()
    guard.poll_enable()
    assert guard.enabled
    assert backend.calls == ['stop', 'enable']


@pytest.mark.parametrize('change', [dict(stationary=False), dict(queued=1),
                                   dict(error=31), dict(connected=False)])
def test_state5_enable_still_rejects_unsafe_preconditions(rig, change):
    guard, backend, _, _, send = rig
    send('claim', mobile=False)
    backend.state.update(state=5, **change)
    with pytest.raises((Rejected, RuntimeError)):
        send('enable')
    assert not backend.calls and not guard.enabled


def test_gripper_speed_is_per_action_and_default_is_preserved(rig):
    guard, backend, _, _, send = start(rig)
    assert guard.status()['limits']['gripper_speed'] == 5000
    send('open', speed=600)
    assert backend.gripper_speed == 600
    send('close')
    assert backend.gripper_speed == 1500


@pytest.mark.parametrize('speed', [0, -1, 5001, 1.5, True, None, '500', float('nan')])
def test_invalid_gripper_speed_never_reaches_backend(rig, speed):
    guard, backend, _, _, send = start(rig)
    before = list(backend.calls)
    with pytest.raises(Rejected, match='gripper speed'):
        send('open', speed=speed)
    assert backend.calls == before
    assert not guard.gripper_active
