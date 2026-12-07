import time

from PyQt5.QtCore import QObject, QTimer, pyqtSignal

from ..process_manager import ManagedProcess
from .diagnostics import DriverEvents
from .hardware import LABELS, health, start_blocker, task_blocker
from .monitor import HardwareMonitor


class HardwareSession(QObject):
    """Shared lifetime boundary: a page switch never starts/stops a device."""
    updated = pyqtSignal()
    activity = pyqtSignal(str)
    detail = pyqtSignal(str)

    def __init__(self, parent=None, monitor=None, process=None):
        super().__init__(parent)
        self.monitor = monitor if monitor is not None else HardwareMonitor()
        self.process = process if process is not None else ManagedProcess('整车', self)
        self.process.output.connect(self._output)
        self.process.exited.connect(self._exited)
        self.run = None
        self.started = 0
        self.serial_open = False
        self.states = {}
        self.drivers = DriverEvents()
        self.last_error = ''
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(350)
        self.refresh()

    def start(self, config):
        if self.process.active:
            return
        reason = start_blocker(config, self.monitor.snapshot(), time.monotonic())
        if reason:
            self.activity.emit(reason)
            return
        if self.process.start(config.command()):
            self.run = config
            self.drivers = DriverEvents()
            self.started = time.monotonic()
            self.serial_open = False
            self.activity.emit('启动：' + '、'.join(v for k, v in LABELS.items() if config.selected(k)))
            self.detail.emit(' '.join(config.command()))
        else:
            self.activity.emit('无法启动 ros2，请检查详细日志和终端环境。')
        self.refresh()

    def stop_reason(self):
        return task_blocker(self.monitor.snapshot(), time.monotonic())

    def stop(self):
        reason = self.stop_reason()
        if reason:
            self.activity.emit(reason)
            return False
        self.process.stop()
        self.refresh()
        return True

    def _output(self, line):
        if '串口已打开:' in line and 'serial_node' in line:
            self.serial_open = True
        self.detail.emit(line)
        if self.run and not self.process.stopping:
            issue = self.drivers.feed(line, time.monotonic())
            if issue:
                device, message = issue
                previous = self.states[device].title
                self.refresh()
                if self.states[device].title == previous:
                    self.activity.emit(f'{LABELS[device]}：{message}')

    def _exited(self, code):
        self.run = None
        self.serial_open = False
        self.activity.emit(f'整车启动进程已退出，退出码 {code}。')
        self.refresh()

    def refresh(self):
        self.snapshot = self.monitor.snapshot()
        now = time.monotonic()
        for key, label in LABELS.items():
            new = health(key, self.snapshot, self.run, self.started, now, self.serial_open)
            if self.run and self.run.selected(key) and not self.process.stopping:
                new = self.drivers.current(key, new, self.snapshot)
            old = self.states.get(key)
            self.states[key] = new
            if old and old.title != new.title and (self.run or new.level != 'off'):
                self.activity.emit(f'{label}：{new.title}（{new.detail}）')
        if self.snapshot.error and self.last_error != self.snapshot.error:
            self.activity.emit(self.snapshot.error)
        self.last_error = self.snapshot.error
        self.updated.emit()
