"""Own session-scoped subprocesses without blocking the Qt event loop."""

from collections import deque
import codecs
import os
import signal
import subprocess
import threading
import time

from PyQt5.QtCore import QObject, QTimer, pyqtSignal


class ManagedProcess(QObject):
    output = pyqtSignal(str)
    changed = pyqtSignal()
    exited = pyqtSignal(int)

    def __init__(self, name, parent=None, grace=(3.0, 2.0)):
        super().__init__(parent)
        self.name = name
        self.grace = grace
        self.process = None
        self.pgid = None
        self.stopping = False
        self.stage = 0
        self.deadline = 0.0
        self.reader = None
        self.lines = deque(maxlen=1000)
        self.lock = threading.Lock()
        self.dropped = 0
        self.last_code = None
        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self.poll)

    @property
    def active(self):
        return self.process is not None

    @property
    def pid(self):
        return self.process.pid if self.process is not None else None

    def start(self, argv, env=None):
        if self.active:
            return False
        try:
            self.process = subprocess.Popen(
                argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, start_new_session=True, env=env)
        except OSError as exc:
            self.output.emit(f'{self.name} 启动失败：{exc}')
            return False
        self.pgid = self.process.pid
        self.last_code = None
        self.stopping = False
        self.stage = 0
        self.lines.clear()
        self.dropped = 0
        # Only this reader touches stdout. Bounded queue prevents log floods
        # from starving Qt; no Qt methods are called on the reader thread.
        self.reader = threading.Thread(target=self._read, args=(self.process.stdout,),
                                       name=f'{self.name}-output', daemon=True)
        self.reader.start()
        self.timer.start()
        self.output.emit(f'{self.name} 已启动，PID={self.pid}；进程存在不代表设备就绪。')
        self.changed.emit()
        return True

    def _line(self, line):
        with self.lock:
            if len(self.lines) == self.lines.maxlen:
                self.dropped += 1
            self.lines.append(line)

    def _read(self, stream):
        decoder = codecs.getincrementaldecoder('utf-8')(errors='replace')
        pending = ''
        try:
            while True:
                chunk = os.read(stream.fileno(), 4096)
                if not chunk:
                    break
                pending += decoder.decode(chunk)
                while '\n' in pending or len(pending) >= 4096:
                    end = pending.find('\n')
                    end = min(end, 4096) if end >= 0 else 4096
                    self._line(pending[:end].rstrip('\r'))
                    pending = pending[end+1:] if pending[end:end+1] == '\n' else pending[end:]
            pending += decoder.decode(b'', final=True)
            if pending:
                self._line(pending)
        except (OSError, ValueError) as exc:
            self._line(f'输出读取结束：{exc}')
        finally:
            stream.close()

    def _group_alive(self):
        if self.pgid is None:
            return False
        try:
            os.killpg(self.pgid, 0)
            return True
        except ProcessLookupError:
            return False

    def _signal(self, value):
        try:
            os.killpg(self.pgid, value)
        except ProcessLookupError:
            pass

    def stop(self):
        if not self.active or self.stopping:
            return
        self.stopping = True
        self.stage = 1
        self.deadline = time.monotonic() + self.grace[0]
        self._signal(signal.SIGINT)
        self.output.emit(f'{self.name} 正在退出（SIGINT，仅本窗口启动的进程组）。')
        self.changed.emit()

    def poll(self):
        with self.lock:
            lines = [self.lines.popleft() for _ in range(min(100, len(self.lines)))]
            dropped, self.dropped = self.dropped, 0
        if dropped:
            self.output.emit(f'{self.name} 输出过快，省略 {dropped} 行旧界面日志。')
        for line in lines:
            self.output.emit(f'[{self.name}] {line}')
        if not self.active:
            return
        code = self.process.poll()
        alive = self._group_alive()
        if code is not None and not alive and not self.reader.is_alive():
            # Drain remaining output before signalling completion.
            with self.lock:
                remaining = list(self.lines)
                self.lines.clear()
            for line in remaining:
                self.output.emit(f'[{self.name}] {line}')
            self.last_code = code
            self.process = self.pgid = None
            self.stopping = False
            self.timer.stop()
            self.output.emit(f'{self.name} 已退出，退出码={code}')
            self.changed.emit()
            self.exited.emit(code)
        elif code is not None and not self.stopping:
            # A failed launch parent must not leave its children running.
            self.stop()
        elif self.stopping and time.monotonic() >= self.deadline:
            if self.stage == 1:
                self._signal(signal.SIGTERM)
                self.stage = 2
                self.deadline = time.monotonic() + self.grace[1]
                self.output.emit(f'{self.name} 正常退出超时，发送 SIGTERM。')
            elif self.stage == 2:
                self._signal(signal.SIGKILL)
                self.stage = 3
                self.output.emit(f'{self.name} 仍未退出，发送 SIGKILL；等待系统回收。')
