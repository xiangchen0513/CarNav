import threading
import time
import uuid
from unittest.mock import MagicMock

import pytest

from arm_control.configuration import load_config
from arm_control.motion_guard import MotionGuard, Rejected
from arm_control.enable_operation import EnableOperation


class SlowBackend:
    """A deliberately uninterruptible in-flight call; never connects to hardware."""

    def __init__(self, clock):
        self.clock = clock
        self.entered = threading.Event()
        self.proceed = threading.Event()
        self.calls = []
        self.state = dict(connected=True, error=0, state=4, mode=0, queued=0,
                          stationary=True, pose_mm_rad=[200, 0, 300, 0, 0, 0], joints=[0]*6)
        self.age = 0
        self.stop_error = False

    def snapshot(self):
        return dict(self.state, received=self.clock()-self.age)

    def enable(self, cancel):
        self.calls.append('enable-start')
        self.entered.set()
        if not self.proceed.wait(5):
            raise RuntimeError('test failed to release blocked call')
        # Simulate a late successful SDK return even AFTER cancellation.
        self.state.update(mode=5, state=1)
        self.calls.append('enable-return')

    def stop(self):
        self.calls.append('stop')
        if self.stop_error:
            raise RuntimeError('test stop error')
        self.state['state'] = 4

    def velocity(self, values):
        self.calls.append(('velocity', list(values)))


@pytest.fixture
def slow():
    now = [10.0]
    config = load_config()
    config['allow_motion'] = True
    backend = SlowBackend(lambda: now[0])
    outputs = []
    guard = MotionGuard(backend, config, outputs.append, lambda: now[0])
    session = str(uuid.uuid4())
    sequence = [0]

    def send(action, **extra):
        sequence[0] += 1
        guard.command(dict(session=session, seq=sequence[0], sent_at=now[0], action=action, **extra))

    send('claim', mobile=True)
    send('enable')
    assert backend.entered.wait(1)
    try:
        yield guard, backend, now, send, outputs
    finally:
        guard.disarm('test cleanup', release=True)
        backend.proceed.set()
        guard.finish_shutdown()


def complete(guard, backend):
    backend.proceed.set()
    guard.enable_operation.join()
    guard.tick()


def test_slow_enable_keeps_heartbeats_and_inhibits_all_motion(slow):
    guard, backend, now, send, _ = slow
    for _ in range(10):
        now[0] += .1
        send('jog', arm=[0]*6, base=[0]*3)
        guard.tick()
        assert guard.status()['enabling'] and guard.owner
        assert not guard.enabled
    for action, extra in [('jog', dict(arm=[.01]*6, base=[0]*3)), ('open', {}),
                          ('clear_error', {}), ('enable', {})]:
        with pytest.raises(Rejected):
            send(action, **extra)
    assert backend.calls == ['enable-start']
    complete(guard, backend)
    assert guard.enabled and not guard.enabling
    assert backend.calls == ['enable-start', 'enable-return']
    assert guard.arm == [0]*6 and guard.base == [0]*3
    send('jog', arm=[.01, 0, 0, 0, 0, 0], base=[0]*3)
    guard.tick()
    assert backend.calls[-1][0] == 'velocity'


@pytest.mark.parametrize('cause', ['stop', 'release', 'timeout', 'stale', 'disconnect',
                                   'error', 'handshake_timeout', 'competing', 'pause', 'queued'])
def test_cancelled_enable_never_revives_from_late_result(slow, cause):
    guard, backend, now, send, outputs = slow
    if cause in ('stop', 'release'):
        send(cause)
    elif cause == 'timeout':
        now[0] += .26
        guard.tick()
    elif cause == 'handshake_timeout':
        now[0] = guard.enable_deadline + .01
        guard.last_input = now[0]  # Isolate handshake deadline from the input watchdog.
        guard.tick()
    elif cause == 'competing':
        guard.tick(other_base_publishers=True)
    else:
        if cause == 'stale':
            backend.age = 1
        else:
            backend.state.update({'disconnect': dict(connected=False), 'error': dict(error=31),
                                  'pause': dict(state=3), 'queued': dict(queued=1)}[cause])
        guard.tick()
    assert not guard.enabled and not guard.enabling and guard.stop_pending
    assert outputs[-1] == [0]*3
    if cause in ('timeout', 'release'):
        assert guard.owner is None
        with pytest.raises(Rejected, match='pending'):
            send('claim', mobile=False)
    else:
        with pytest.raises(Rejected, match='pending'):
            send('enable')
    assert backend.calls == ['enable-start']  # No concurrent SDK STOP.
    complete(guard, backend)
    assert backend.calls == ['enable-start', 'enable-return', 'stop']
    assert not guard.enabled and not guard.enabling and not guard.stop_pending
    assert guard.enable_operation is None


def test_stop_after_worker_committed_before_guard_consumes_result(slow):
    guard, backend, _, send, _ = slow
    backend.proceed.set()
    guard.enable_operation.join()
    send('stop')
    guard.tick()
    assert not guard.enabled and not guard.enabling
    assert backend.calls[-1] == 'stop'


def test_failed_cancel_stop_is_visible(slow):
    guard, backend, _, send, _ = slow
    backend.stop_error = True
    send('stop')
    complete(guard, backend)
    assert not guard.stop_ok and not guard.enabled
    assert 'test stop error' in guard.message


def test_shutdown_drains_enable_before_disconnect(slow):
    guard, backend, _, _, _ = slow
    guard.disarm('shutdown', release=True)
    backend.proceed.set()
    guard.finish_shutdown()
    assert guard.owner is None and guard.enable_operation is None
    assert backend.calls[-1] == 'stop' and not guard.enabled


def preparation_backend():
    backend = MagicMock()
    backend.snapshot.side_effect = lambda: dict(
        connected=True, received=time.monotonic(), state=4, error=0, queued=0, stationary=True)
    return backend


def test_stop_preparation_accepts_only_fresh_stopped_feedback():
    backend = preparation_backend()
    operation = EnableOperation(backend, prepare_stop=True)
    operation.start()
    operation.join()
    assert operation.result['ready']
    assert [call[0] for call in backend.method_calls] == ['stop', 'snapshot', 'enable']


@pytest.mark.parametrize('change', [dict(error=31), dict(queued=1), dict(state=3),
                                   dict(state=1), dict(connected=False), dict(received=0)])
def test_stop_preparation_rejects_bad_feedback_without_enabling(change):
    backend = preparation_backend()
    backend.snapshot.side_effect = lambda: dict(dict(
        connected=True, received=time.monotonic(), state=4, error=0, queued=0,
        stationary=True), **change)
    operation = EnableOperation(backend, prepare_stop=True)
    operation.start()
    operation.join()
    assert not operation.result['ready']
    backend.enable.assert_not_called()
    assert backend.stop.call_count == 2  # Preparation and failure cleanup.


@pytest.mark.parametrize('change', [dict(state=5), dict(stationary=False), dict(received='old')])
def test_stop_preparation_waits_instead_of_accepting_unconfirmed_stop(change):
    backend = preparation_backend()
    old = time.monotonic() - .01
    values = dict(change)
    if values.get('received') == 'old':
        values['received'] = old
    backend.snapshot.side_effect = lambda: dict(dict(
        connected=True, received=time.monotonic(), state=4, error=0, queued=0,
        stationary=True), **values)
    operation = EnableOperation(backend, prepare_stop=True)
    operation.cancelled.wait = lambda timeout: operation.cancelled.set()
    operation.start()
    operation.join()
    assert not operation.result['ready']
    backend.enable.assert_not_called()


def test_stop_preparation_timeout_does_not_enable():
    backend = preparation_backend()
    backend.snapshot.side_effect = lambda: dict(
        connected=True, received=time.monotonic(), state=5, error=0, queued=0, stationary=True)
    operation = EnableOperation(backend, prepare_stop=True)
    operation.start()
    operation.join()
    assert 'no fresh stationary state=4' in operation.result['error']
    backend.enable.assert_not_called()


def test_failed_preparation_stop_does_not_enable_and_reports_cleanup_failure():
    backend = preparation_backend()
    backend.stop.side_effect = RuntimeError('SDK stop failed')
    operation = EnableOperation(backend, prepare_stop=True)
    operation.start()
    operation.join()
    assert not operation.result['ready']
    assert 'SDK stop failed' in operation.result['stop_error']
    backend.enable.assert_not_called()


def test_cancel_during_stop_preparation_cannot_enable_after_late_return():
    backend = preparation_backend()
    entered, proceed = threading.Event(), threading.Event()

    def blocked_stop():
        entered.set()
        assert proceed.wait(2)

    backend.stop.side_effect = blocked_stop
    operation = EnableOperation(backend, prepare_stop=True)
    operation.start()
    try:
        assert entered.wait(1)
        assert operation.cancel()
    finally:
        proceed.set()
        operation.join()
    assert not operation.result['ready']
    backend.enable.assert_not_called()
