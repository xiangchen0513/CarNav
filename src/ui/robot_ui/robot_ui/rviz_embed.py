"""X11-only foreign-window embedding. Discovery runs outside the GUI thread."""

import json
import queue
import subprocess
import sys
import threading
import time

from PyQt5.QtCore import QEvent, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QWindow
from PyQt5.QtWidgets import QLabel, QVBoxLayout, QWidget


def probe_window(pid, timeout, cancel, host):
    process = subprocess.Popen(
        [sys.executable, '-m', 'robot_ui.x11_probe', '--pid', str(pid), '--timeout', str(timeout), '--host', str(host)],
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        deadline = time.monotonic() + timeout + 2
        while not cancel.is_set() and time.monotonic() < deadline:
            try:
                output, error = process.communicate(timeout=.2)
            except subprocess.TimeoutExpired:
                continue
            if not output.strip():
                raise RuntimeError(error.strip()[:500] or f'X11 helper exit={process.returncode}')
            result = json.loads(output)
            if 'error' in result:
                raise RuntimeError(result['error'])
            return result['xid']
        if not cancel.is_set():
            raise TimeoutError('X11 窗口查询超时，已停止辅助进程')
        return None
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.communicate(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.communicate()


class RvizEmbed(QWidget):
    message = pyqtSignal(str)
    state_changed = pyqtSignal(str)

    def __init__(self, parent=None, timeout=20.0):
        super().__init__(parent)
        self.timeout = timeout
        self.layout = QVBoxLayout(self)
        self.layout.setContentsMargins(0, 0, 0, 0)
        self.placeholder = QLabel('RViz 尚未启动\n可先打开 RViz 验证窗口，无需启动雷达。')
        self.placeholder.setAlignment(Qt.AlignCenter)
        self.placeholder.setMinimumSize(400, 240)
        self.layout.addWidget(self.placeholder)
        self.foreign = None
        self.container = QWidget(self)
        self.container.setAttribute(Qt.WA_NativeWindow)
        self.container.installEventFilter(self)
        self.layout.addWidget(self.container)
        self.container.hide()
        self.cancel = threading.Event()
        self.worker = None
        self.results = queue.Queue()
        self.generation = 0
        self.is_alive = lambda: False
        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._poll)
        self.timer.start()

    @property
    def searching(self):
        return self.worker is not None and self.worker.is_alive()

    def attach(self, pid, is_alive):
        if self.searching:
            return False
        self.detach()
        self.is_alive = is_alive
        self.cancel = threading.Event()
        generation, cancel = self.generation, self.cancel
        self.placeholder.setText('等待 RViz 创建窗口…\n窗口可能短暂独立出现。')
        self.state_changed.emit('等待窗口')
        self.placeholder.hide()
        self.container.show()
        host = int(self.container.winId())

        def discover():
            try:
                xid = probe_window(pid, self.timeout, cancel, host)
                if not cancel.is_set():
                    self.results.put((generation, xid, ''))
            except Exception as exc:
                if not cancel.is_set():
                    self.results.put((generation, None, str(exc)))

        self.worker = threading.Thread(target=discover, name='rviz-window-search', daemon=True)
        self.worker.start()
        return True

    def _poll(self):
        while not self.results.empty():
            generation, xid, error = self.results.get_nowait()
            if generation != self.generation or not self.is_alive():
                continue
            if xid is None:
                self.container.hide()
                self.placeholder.show()
                self.placeholder.setText('嵌入失败；RViz 可继续作为独立窗口使用。\n' + error[:250])
                self.state_changed.emit('嵌入失败 / 独立窗口')
                self.message.emit(f'RViz 窗口识别超时：{error}')
                continue
            self.foreign = QWindow.fromWinId(xid)
            if self.foreign is None:
                self.container.hide()
                self.placeholder.show()
                self.placeholder.setText('当前 Qt 显示平台不支持外部窗口嵌入。')
                self.state_changed.emit('嵌入不支持')
                self.message.emit('QWindow.fromWinId 失败；请使用独立窗口。')
                continue
            self.foreign.resize(self.container.size())
            self.state_changed.emit('已嵌入')
            self.message.emit(f'已嵌入 RViz 主窗口 0x{xid:x}；请验证点云、鼠标和菜单。')

    def cancel_search(self):
        self.cancel.set()
        self.generation += 1

    def eventFilter(self, obj, event):
        if obj is self.container and event.type() == QEvent.Resize and self.foreign is not None:
            self.foreign.resize(event.size())
        return super().eventFilter(obj, event)

    def detach(self, text='RViz 尚未启动'):
        """Clear after the foreign process exits, not while OGRE is rendering."""
        self.cancel_search()
        self.container.hide()
        if self.foreign is not None:
            self.foreign.deleteLater()
            self.foreign = None
        self.placeholder.setText(text)
        self.placeholder.show()
