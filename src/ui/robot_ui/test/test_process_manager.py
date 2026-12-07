import signal
import sys

from robot_ui.process_manager import ManagedProcess


def test_failed_start_is_reported_and_retry_possible(app, pump):
    process = ManagedProcess('test')
    messages = []
    process.output.connect(messages.append)
    assert not process.start(['/nonexistent/robot-ui-command'])
    assert not process.active and messages
    assert process.start([sys.executable, '-c', 'print("synthetic output")'])
    pump(lambda: not process.active)
    assert process.last_code == 0
    assert any('synthetic output' in message for message in messages)


def test_repeated_start_and_shutdown_only_owned_group(app, pump):
    owned = ManagedProcess('owned', grace=(.2, .2))
    other = ManagedProcess('other', grace=(.2, .2))
    try:
        assert owned.start([sys.executable, '-c', 'import time; time.sleep(30)'])
        assert other.start([sys.executable, '-c', 'import time; time.sleep(30)'])
        pid = owned.pid
        assert not owned.start([sys.executable, '-c', 'pass'])
        assert owned.pid == pid
        owned.stop()
        owned.stop()
        pump(lambda: not owned.active)
        assert other.active and other.process.poll() is None
    finally:
        owned.stop()
        other.stop()
        pump(lambda: not owned.active and not other.active)


def test_uncooperative_child_escalates_without_blocking(app, pump):
    process = ManagedProcess('stubborn', grace=(.1, .1))
    messages = []
    process.output.connect(messages.append)
    try:
        process.start([sys.executable, '-u', '-c',
                       'import signal,time; signal.signal(signal.SIGINT,signal.SIG_IGN); '
                       'signal.signal(signal.SIGTERM,signal.SIG_IGN); print("READY"); time.sleep(30)'])
        pump(lambda: any('READY' in message for message in messages))
        process.stop()
        pump(lambda: not process.active)
        assert process.last_code == -signal.SIGKILL
        assert any('SIGTERM' in message for message in messages)
        assert any('SIGKILL' in message for message in messages)
    finally:
        process.stop()
        pump(lambda: not process.active)


def test_output_buffer_is_bounded(app):
    process = ManagedProcess('logs')
    for index in range(2000):
        process._line(str(index))
    assert len(process.lines) == 1000
    assert process.dropped == 1000
    assert process.lines[0] == '1000'
