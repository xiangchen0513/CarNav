import time
from collections import deque
from shlex import join

from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QPlainTextEdit,
    QPushButton, QStackedWidget, QVBoxLayout, QWidget,
)

from .hardware import Configuration, start_blocker


def label(text, style):
    widget = QLabel(text)
    widget.setObjectName(style)
    return widget


class HardwarePage(QWidget):
    config_changed = pyqtSignal()
    start_requested = pyqtSignal(object)
    stop_requested = pyqtSignal()

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(26, 18, 26, 16)
        layout.setSpacing(9)
        title = QHBoxLayout()
        title.addWidget(label('硬件管理', 'pageTitle'))
        title.addStretch()
        self.phase = label('', 'phase')
        title.addWidget(self.phase)
        layout.addLayout(title)
        layout.addWidget(label('01   /   启动设备', 'section'))
        card = QFrame()
        card.setObjectName('card')
        grid = QGridLayout(card)
        self.form = card
        self.checks = {}
        for i, (key, name, hint) in enumerate([
                ('chassis', '移动底盘', 'STM32 · 串口驱动'), ('imu', '随底盘启动 IMU', 'WIT · 惯性数据'),
                ('lidar', 'MID360 雷达', '点云 + 二维扫描'), ('arm', 'xArm 机械臂', '控制器连接与反馈'),
                ('camera', 'D435 相机', 'RGB + 对齐深度')]):
            box = QCheckBox(name)
            box.setChecked(True)
            grid.addWidget(box, i // 2 * 2, i % 2)
            if key != 'arm':
                grid.addWidget(label(hint, 'hint'), i // 2 * 2 + 1, i % 2)
            self.checks[key] = box
        arm_options = QWidget()
        opts = QVBoxLayout(arm_options)
        opts.setContentsMargins(22, 0, 0, 0)
        self.motion = QCheckBox('使能机械臂')
        explanation = '勾选后，遥控页获取控制权时才使能实机；启动时不会使能。'
        self.motion.setToolTip(explanation)
        opts.addWidget(self.motion)
        hint = label(explanation, 'hint')
        hint.setWordWrap(True)
        opts.addWidget(hint)
        grid.addWidget(arm_options, 3, 1, 2, 1)
        layout.addWidget(card)
        self.more = QPushButton('更多选项与启动命令 ▸')
        self.more.setCheckable(True)
        layout.addWidget(self.more)
        self.advanced = QWidget()
        advanced = QVBoxLayout(self.advanced)
        advanced.setContentsMargins(0, 0, 0, 0)
        row = QHBoxLayout()
        row.addWidget(QLabel('机械臂模型'))
        self.model = QComboBox()
        for title, key in [('随 xArm 启动配置', 'auto'), ('隐藏', 'hidden'), ('使用实时反馈', 'live')]:
            self.model.addItem(title, key)
        row.addWidget(self.model)
        row.addStretch()
        advanced.addLayout(row)
        self.model_hint = label('', 'hint')
        advanced.addWidget(self.model_hint)
        self.command = label('', 'command')
        self.command.setWordWrap(True)
        advanced.addWidget(self.command)
        layout.addWidget(self.advanced)
        self.advanced.hide()
        self.more.toggled.connect(self.advanced.setVisible)
        actions = QHBoxLayout()
        self.start = QPushButton('启动整车')
        self.start.setObjectName('primary')
        self.stop = QPushButton('停止整车')
        actions.addWidget(self.start)
        actions.addWidget(self.stop)
        actions.addStretch()
        layout.addLayout(actions)
        self.reason = label('', 'hint')
        self.reason.setWordWrap(True)
        layout.addWidget(self.reason)
        logbar = QHBoxLayout()
        logbar.addWidget(label('02   /   运行事件', 'section'))
        logbar.addStretch()
        self.log_switch = QPushButton('详细日志')
        self.log_switch.setCheckable(True)
        logbar.addWidget(self.log_switch)
        layout.addLayout(logbar)
        self.logs = QStackedWidget()
        self.pending = deque(maxlen=500)
        for maximum in (200, 1000):
            log = QPlainTextEdit()
            log.setReadOnly(True)
            log.setMaximumBlockCount(maximum)
            self.logs.addWidget(log)
        self.log_switch.toggled.connect(lambda on: self.logs.setCurrentIndex(int(on)))
        layout.addWidget(self.logs, 1)
        self.start.clicked.connect(lambda: self.start_requested.emit(self.config()))
        self.stop.clicked.connect(self.stop_requested)
        self.checks['arm'].toggled.connect(self._arm_changed)
        for box in (*self.checks.values(), self.motion):
            box.toggled.connect(self.config_changed)
        self.model.currentIndexChanged.connect(self.config_changed)

    def _arm_changed(self, enabled):
        if not enabled:
            self.motion.setChecked(False)

    def config(self):
        return Configuration(**{key: box.isChecked() for key, box in self.checks.items()},
                             model=self.model.currentData(), motion=self.motion.isChecked())

    def add_event(self, line):
        self.logs.widget(0).appendPlainText(time.strftime('%H:%M:%S  ') + line)

    def render(self, session):
        config = self.config()
        active = session.process.active
        self.form.setEnabled(not active)
        self.checks['imu'].setEnabled(config.chassis)
        self.model.setEnabled(not active)
        self.motion.setEnabled(not active and config.arm)
        self.command.setText(join(config.command()))
        if config.model == 'hidden':
            display = '隐藏机械臂模型'
        elif config.model == 'auto' and not config.arm:
            display = '预设固定姿态'
        else:
            display = '实机关节姿态' if config.arm else '实时关节姿态（需要外部反馈）'
        self.model_hint.setText('本次显示：' + display)
        reason = (session.stop_reason() if active else
                  start_blocker(config, session.snapshot, time.monotonic()))
        self.reason.setText(reason or ('运行配置已锁定；停止只影响本窗口启动的进程。' if active else ''))
        self.reason.setVisible(bool(self.reason.text()))
        self.start.setEnabled(not active and not reason)
        self.stop.setEnabled(active and not session.process.stopping and not reason)
        self.phase.setText('正在停止' if session.process.stopping else '启动进程运行中' if active else '整车未启动')
        if self.pending:
            self.logs.widget(1).appendPlainText('\n'.join(self.pending))
            self.pending.clear()
