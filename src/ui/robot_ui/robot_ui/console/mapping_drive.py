"""Focus-scoped chassis keyboard shared by mapping and navigation workspaces."""
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout

from .chassis_gate import ChassisGate, ChassisPort, SpeedSettings
from .teleop_page import BASE_KEYS, NORMAL, STRAFE, UPPER, StopControl, decode

LOWER = {v: k for k, v in UPPER.items()}

class MappingDrive(QFrame):
    def __init__(self, tasks, mode='mapping'):
        super().__init__()
        self.tasks = tasks
        self.mode = mode
        self.context = self.node = self.gate = self.display = None
        self.speed = SpeedSettings()
        self.held = {}
        self.upper = None
        self.setFocusPolicy(Qt.StrongFocus)
        self.setObjectName('card')
        row = QHBoxLayout(self)
        row.setContentsMargins(6, 4, 6, 4)
        left = QVBoxLayout()
        row.addLayout(left)
        self.on = self.button('使能控制', self.enable)
        left.addWidget(self.on)
        left.addWidget(self.button('失能控制', self.disable))
        self.status = QLabel('已失能')
        left.addWidget(self.status)
        keys = QGridLayout()
        keys.setSpacing(2)
        row.addLayout(keys, 3)
        self.caps = {}
        for i, key in enumerate(BASE_KEYS):
            cap = self.button('', None)
            cap.setAttribute(Qt.WA_TransparentForMouseEvents)
            keys.addWidget(cap, i//3, i%3)
            self.caps[key] = cap
        self.controls = right = QGridLayout()
        right.setSpacing(2)
        row.addLayout(right, 3)
        for i, (key, title) in enumerate(zip('qwezxc', ('速+', '线+', '角+', '速−', '线−', '角−'))):
            cap = self.button(f'{key} {title}', lambda _, k=key: self.adjust(k))
            self.caps[key] = cap
            right.addWidget(cap, i//3, i%3)
        self.speed_tiles = []
        if self.mode == 'mapping':
            self.stop_control = StopControl('急停：SPACE')
            self.stop_button = self.stop_control.button
            right.addWidget(self.stop_control, 0, 3, 2, 1)
            tiles = QHBoxLayout()
            tiles.setSpacing(3)
            right.addLayout(tiles, 2, 0, 1, 4)
            for axis in ('X 前后', 'Y 横移', 'Z 旋转'):
                tile = QFrame()
                tile.setFrameShape(QFrame.StyledPanel)
                stack = QVBoxLayout(tile)
                stack.setContentsMargins(4, 1, 4, 1)
                stack.setSpacing(0)
                title = QLabel(axis)
                title.setObjectName('hint')
                value = QLabel()
                value.setObjectName('section')
                stack.addWidget(title)
                stack.addWidget(value)
                tiles.addWidget(tile, 1)
                self.speed_tiles.append(value)
        else:
            self.stop_button = self.button('Stop', None)
            self.stop_button.setStyleSheet('background:#a23430;color:white;padding:2px')
            right.addWidget(self.stop_button, 0, 3)
            self.reading = QLabel()
            self.reading.setObjectName('hint')
            self.reading.setAlignment(Qt.AlignCenter)
            right.addWidget(self.reading, 1, 3)
            right.setRowStretch(2, 1)  # Reserved for waypoint controls.
        self.stop_button.pressed.connect(self.stop_motion)
        self.stop_button.setToolTip('停止本页手动底盘指令：SPACE')
        self.stop_button.setAccessibleName('底盘软件急停')
        self.adjust(None)
        self.set_case(False)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)

    @staticmethod
    def button(text, callback):
        widget = QPushButton(text)
        widget.setFocusPolicy(Qt.NoFocus)
        widget.setStyleSheet('QPushButton {padding:2px;} QPushButton:pressed {background:#24614e;color:white;}')
        if callback:
            widget.clicked.connect(callback)
        return widget

    def adjust(self, key):
        if key:
            self.speed.change(key)
        linear, angular = self.speed.linear, self.speed.angular
        if self.speed_tiles:
            for label, text in zip(self.speed_tiles, (f'{linear:.3f} m/s', f'{linear:.3f} m/s',
                                                     f'{angular:.3f} rad/s')):
                label.setText(text)
        else:
            self.reading.setText(f'线 {linear:.2f} m/s\n角 {angular:.2f} rad/s')

    def set_case(self, upper):
        if upper == self.upper:
            return
        self.upper = upper
        if self.gate:
            self.gate.stop()
            for key in self.caps:
                self.caps[key].setDown(False)
        for key, desc in zip(BASE_KEYS, STRAFE if upper else NORMAL):
            self.caps[key].setText(f'{UPPER[key] if upper else key}\n{desc}')

    def notice(self, text):
        self.status.setToolTip(text)
        self.tasks.hardware.activity.emit(text)

    def available(self):
        if self.tasks.launch.stopping:
            return False
        if self.mode == 'mapping':
            return self.tasks.mode == 'mapping'
        snap = self.tasks.hardware.monitor.snapshot()
        return (not self.tasks.mode and not self.tasks.hardware.process.stopping
                and snap.ready and not snap.error and time.monotonic() - snap.graph_at <= 3
                and not snap.nodes.intersection({'/cartographer_node', '/bt_navigator',
                                                 '/nav_input_readiness_probe', '/nav_tf_readiness_probe'}))

    def enable(self):
        if self.gate or not self.available():
            return
        try:
            import rclpy
            from rclpy.context import Context
            if QApplication.platformName() == 'xcb':
                from Xlib.display import Display
                self.display = Display()
            self.context = Context()
            rclpy.init(args=[], context=self.context)
            self.node = rclpy.create_node(f'{self.mode}_keyboard', context=self.context)
            self.node.status = self.tasks.hardware.monitor.snapshot().arm
            self.gate = ChassisGate(ChassisPort(self.node), self.notice, self.speed)
            # DDS discovery is asynchronous on a newly created node.
            self.status.setText('发现底盘中')
            self.setFocus()
            self.last_tick = time.monotonic()
            self.discovery_until = self.last_tick + 2
            self.timer.start(40)
        except Exception as exc:
            self.disable()
            self.notice(str(exc))

    def stop_motion(self):
        for cap in self.caps.values():
            cap.setDown(False)
        if self.gate:
            self.gate.stop()

    def disable(self):
        self.timer.stop()
        try:
            if self.gate:
                self.gate.disable()
        finally:
            self.gate = None
            self.held.clear()
            self.stop_motion()
            if self.node:
                self.node.destroy_node()
            if self.context and self.context.ok():
                self.context.shutdown()
            if self.display:
                self.display.close()
            self.context = self.node = self.display = None
            self.status.setText('已失能')

    def tick(self):
        try:
            now = time.monotonic()
            if (not self.hasFocus() or not self.window().isActiveWindow() or not self.isVisible()
                    or not self.available() or now-self.last_tick > .2):
                self.disable()
                return
            self.last_tick = now
            if self.display:
                # Qt may retain logical focus when a foreign X11 child (RViz) takes input.
                focus = self.display.get_input_focus().focus
                if getattr(focus, 'id', None) != int(self.window().winId()):
                    self.disable()
                    return
            self.node.status = self.tasks.hardware.monitor.snapshot().arm
            if not self.gate.enabled:
                if self.gate.port.blocker() and now < self.discovery_until:
                    return
                self.gate.enable()
            self.gate.tick()
            if not self.gate.enabled:
                self.disable()
            else:
                self.status.setText('已使能')
        except Exception as exc:
            self.disable()
            self.notice(f'底盘遥控中断：{exc}')

    def focusOutEvent(self, event):
        self.disable()
        super().focusOutEvent(event)

    def keyPressEvent(self, event):
        if not self.gate or not self.gate.enabled or event.isAutoRepeat():
            return
        upper = bool(event.nativeModifiers() & 2) ^ bool(event.modifiers() & Qt.ShiftModifier)
        self.set_case(upper)
        key = decode(event, upper)
        physical = event.nativeScanCode() or event.key()
        if physical in self.held or not key:
            return
        if key == 'space':
            for cap in self.caps.values():
                cap.setDown(False)
        self.gate.press(key)
        self.held[physical] = key
        cap = self.caps.get(LOWER.get(key, key))
        if cap:
            cap.setDown(True)
        self.adjust(None)

    def keyReleaseEvent(self, event):
        if self.gate and not event.isAutoRepeat():
            key = self.held.pop(event.nativeScanCode() or event.key(), None)
            if key:
                self.gate.release(key)
                cap = self.caps.get(LOWER.get(key, key))
                if cap:
                    cap.setDown(False)
