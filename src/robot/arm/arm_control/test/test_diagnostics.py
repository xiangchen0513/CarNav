from unittest.mock import MagicMock

from arm_control.diagnostics import TransitionLog
from rclpy.logging import get_logger


def test_transition_log_deduplicates_heartbeats_but_keeps_changes():
    logger = MagicMock()
    now = [0.0]
    trace = TransitionLog(logger, lambda: now[0])
    for _ in range(100):
        trace.emit('velocity', 'zero')
    logger.info.assert_called_once_with('zero')
    trace.emit('velocity', 'moving')
    trace.emit('velocity', 'zero')
    assert logger.info.call_count == 3
    trace.emit('reject', 'no lease', 'warning', repeat_sec=2)
    now[0] = 1
    trace.emit('reject', 'no lease', 'warning', repeat_sec=2)
    logger.warning.assert_called_once_with('no lease')
    now[0] = 2
    trace.emit('reject', 'no lease', 'warning', repeat_sec=2)
    assert logger.warning.call_count == 2


def test_real_rclpy_logger_allows_transitions_between_severities():
    trace = TransitionLog(get_logger('teleop_trace_test'))
    for level in ('warning', 'info', 'error', 'info'):
        trace.emit('state', 'test state transition', level)
