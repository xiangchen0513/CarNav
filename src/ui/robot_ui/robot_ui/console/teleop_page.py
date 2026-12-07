"""Joint teleoperation workspace. Key caps show physical input, not execution."""
import time
from math import degrees

from PyQt5.QtCore import QEvent, QRect, QSize, Qt, QTimer
from PyQt5.QtGui import QFont, QFontMetrics, QPalette, QRegion
from PyQt5.QtWidgets import (QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel,
                             QPushButton, QSizePolicy, QSlider, QStyle, QStyleOptionButton,
                             QStylePainter, QVBoxLayout, QWidget)
from arm_teleop.arm_input import DEFAULT_TCP_PERCENT
from arm_teleop.base_input import SPEED_KEYS
from arm_teleop.presentation import key_function, pose_text

from .hardware_page import label
from .teleop_control import RosTeleop, TeleopControl
from .chassis_gate import ChassisGate, SpeedSettings


BASE_KEYS = 'uiojklm,.'
NORMAL = ('前进左转', '前进', '前进右转', '左转', '停止', '右转', '后退右转', '后退', '后退左转')
STRAFE = ('左前', '前进', '右前', '左移', '停止', '右移', '左后', '后退', '右后')
UPPER = dict(zip(BASE_KEYS, 'UIOJKLM<>'))
CHASSIS_KEYS = set(BASE_KEYS) | set(UPPER.values()) | set('qwezxc') | {'space'}
PAD_NAV = {Qt.Key_Insert: 'n0', Qt.Key_End: 'n1', Qt.Key_Down: 'n2', Qt.Key_PageDown: 'n3',
           Qt.Key_Left: 'n4', Qt.Key_Clear: 'n5', Qt.Key_Right: 'n6', Qt.Key_Home: 'n7',
           Qt.Key_Up: 'n8', Qt.Key_PageUp: 'n9', Qt.Key_Delete: 'ndot'}


def decode(event, upper):
    code = event.key()
    if event.modifiers() & Qt.KeypadModifier:
        if Qt.Key_0 <= code <= Qt.Key_9:
            return 'n' + chr(code)
        if code in (Qt.Key_Enter, Qt.Key_Return):
            return 'nenter'
        if code in (Qt.Key_Period, Qt.Key_Comma):
            return 'ndot'
        return PAD_NAV.get(code)
    if code == Qt.Key_Enter:  # Qt's dedicated keypad Enter key (X11 KP_Enter)
        return 'nenter'
    if code == Qt.Key_Space:
        return 'space'
    if event.modifiers() & (Qt.ControlModifier | Qt.AltModifier | Qt.MetaModifier):
        return None
    char = chr(code).lower() if 0 < code < 128 else ''
    char = {'<': ',', '>': '.'}.get(char, char)
    if char in BASE_KEYS and char:
        return UPPER[char] if upper else char
    return char if char and char in 'qwezxcs' else None


def section(grid, row, column, title, mode_label=None):
    card = QFrame()
    card.setObjectName('card')
    layout = QVBoxLayout(card)
    layout.setContentsMargins(8, 6, 8, 8)
    heading = label(title, 'section')
    heading.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
    if mode_label is None:
        layout.addWidget(heading)
    else:
        header = QHBoxLayout()
        header.addWidget(heading)
        header.addStretch()
        mode_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        mode_label.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        header.addWidget(mode_label)
        layout.addLayout(header)
    grid.addWidget(card, row, column)
    return layout


class TeleopButton(QPushButton):
    """Fit the caption to the allocated key, without inflating layout size hints."""
    def __init__(self, text='', keycap=False):
        super().__init__(text)
        self.keycap = keycap
        self.font_px = None
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setFocusPolicy(Qt.NoFocus)

    def text_size(self, px):
        font = QFont(self.font())
        font.setPixelSize(px)
        metrics = QFontMetrics(font)
        lines = self.text().split('\n')
        return QSize(max(metrics.horizontalAdvance(line) for line in lines),
                     metrics.height() + (len(lines) - 1) * metrics.lineSpacing())

    def sizeHint(self):
        return self.text_size(14) + QSize(10, 8)

    def minimumSizeHint(self):
        return self.sizeHint()

    def setText(self, text):
        super().setText(text)
        self.fit_caption()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.fit_caption()

    def fit_caption(self):
        available = self.size() - QSize(10, 8)
        rows = self.text().count('\n') + 1
        px = (max(14, min(36, int(available.height() * .65 / rows))) if self.keycap
              else max(14, min(22, self.height() // 2)))
        while px > 14:
            size = self.text_size(px)
            if size.width() <= available.width() and size.height() <= available.height():
                break
            px -= 1
        if px != self.font_px:
            self.font_px = px
            style = f'QPushButton {{font-size:{px}px; padding:3px;}}'
            if self.keycap:
                style += 'QPushButton:pressed {background:#24614e;color:white;}'
            self.setStyleSheet(style)


class ChassisKey(TeleopButton):
    def __init__(self):
        super().__init__(keycap=True)

    def description_font(self):
        font = QFont(self.font())
        font.setPixelSize(max(14, min(20, round((self.font_px or 14) * .70))))
        return font

    def paintEvent(self, event):
        symbol, separator, description = self.text().partition('\n')
        if not separator:
            return super().paintEvent(event)
        option = QStyleOptionButton()
        self.initStyleOption(option)
        option.text = ''
        painter = QStylePainter(self)
        painter.drawControl(QStyle.CE_PushButton, option)
        area = self.style().subElementRect(QStyle.SE_PushButtonContents, option, self)
        small = self.description_font()
        h1, h2 = self.fontMetrics().height(), QFontMetrics(small).height()
        y = area.y() + (area.height() - h1 - h2) // 2
        painter.setPen(Qt.white if self.isDown() else option.palette.color(QPalette.ButtonText))
        for text, font, height in ((symbol, self.font(), h1), (description, small, h2)):
            painter.setFont(font)
            painter.drawText(QRect(area.x(), y, area.width(), height), Qt.AlignCenter, text)
            y += height


class StopControl(QWidget):
    """Keep the round button and its caption together within the stop column."""
    gap = 4
    compact_diameter = 96

    def __init__(self, title):
        super().__init__()
        self.button = QPushButton('Stop', self)
        self.button.setFocusPolicy(Qt.NoFocus)
        self.caption = label(title, 'hint')
        self.caption.setParent(self)
        self.caption.setAlignment(Qt.AlignCenter)
        self.diameter = 0

    def minimumSizeHint(self):
        caption = self.caption.sizeHint()
        return QSize(max(48, caption.width()), 48 + self.gap + caption.height())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        caption_h = self.caption.sizeHint().height()
        available = max(2, min(self.width() - 8, self.height() - caption_h - self.gap))
        # Keep the compact layout intact; leave most additional space as margin.
        side = min(available, self.compact_diameter) + max(0, available - self.compact_diameter) * 2 // 5
        side -= side % 2
        y = (self.height() - side - self.gap - caption_h) // 2
        self.button.setGeometry((self.width() - side) // 2, y, side, side)
        self.caption.setGeometry(0, y + side + self.gap, self.width(), caption_h)
        if side != self.diameter:
            self.diameter = side
            self.button.setMask(QRegion(self.button.rect(), QRegion.Ellipse))
            self.button.setStyleSheet(
                'QPushButton {background:#a23430;color:white;padding:0;'
                f'border-radius:{side // 2}px;font-size:{max(14, side // 4)}px;}}'
                'QPushButton:pressed {background:#601e1b;} QPushButton:disabled {background:#8c817e;}')


class TeleopPage(QWidget):
    def __init__(self, transport_factory=RosTeleop, base_reserved=lambda: False):
        super().__init__()
        self.factory = transport_factory
        self.base_reserved = base_reserved
        self.transport = self.control = self.display = None
        self.transport_error = ''
        self.chassis = None
        self.base_speed = SpeedSettings()
        self.upper = False
        self.held = {}
        self.caps = {}
        self.timer = QTimer(self)
        self.timer.setInterval(40)
        self.timer.timeout.connect(self.tick)
        layout = QVBoxLayout(self)
        layout.addWidget(label('联合遥控', 'pageTitle'))
        cards = QGridLayout()
        layout.addLayout(cards, 1)
        for col in range(2):
            cards.setColumnStretch(col, 1)
        for row, weight in enumerate((2, 4, 3, 2)):
            cards.setRowStretch(row, weight)
        box = section(cards, 0, 0, '底盘  /  键盘门控')
        line = QHBoxLayout()
        box.addLayout(line)
        self.base_on, self.base_off = TeleopButton('使能控制'), TeleopButton('失能控制')
        for button, enabled in ((self.base_on, True), (self.base_off, False)):
            button.clicked.connect(lambda _, value=enabled: self.set_base_gate(value))
            line.addWidget(button, 1)
        self.base_state = QLabel()
        self.status_font_px = None
        box.addWidget(self.base_state)
        self.base_hint = label('', 'hint')
        self.base_hint.setWordWrap(True)
        self.base_hint.hide()
        box.addWidget(self.base_hint)
        box.addStretch(1)
        self.base_title = label('', 'hint')
        box = section(cards, 1, 0, '底盘  /  方向', self.base_title)
        self.key_grid(box, BASE_KEYS, 3)
        box = section(cards, 2, 0, '底盘  /  调速与停止')
        line = QHBoxLayout()
        box.addLayout(line)
        self.key_grid(line, 'qwezxc', 3)
        self.stop_button(line, 'space', '急停:SPACE')
        box = section(cards, 3, 0, '底盘  /  速度设定')
        box.addWidget(label(f'上限：线速度 {self.base_speed.max_linear:g} m/s   ·   '
                            f'角速度 {self.base_speed.max_angular:g} rad/s', 'hint'))
        values = QHBoxLayout()
        box.addLayout(values)
        self.speed_values = []
        for title in ('X  前后', 'Y  横移', 'Z  旋转'):
            tile = QFrame()
            tile.setFrameShape(QFrame.StyledPanel)
            stack = QVBoxLayout(tile)
            stack.setContentsMargins(5, 3, 5, 3)
            stack.addWidget(label(title, 'hint'))
            reading = label('', 'section')
            stack.addWidget(reading)
            values.addWidget(tile, 1)
            self.speed_values.append(reading)
        box = section(cards, 0, 1, '机械臂  /  操作权限')
        line = QHBoxLayout()
        box.addLayout(line)
        self.actions = {}
        for key, title in [('claim', '获取控制权'), ('release', '释放控制权')]:
            button = TeleopButton(title)
            button.clicked.connect(lambda _, k=key: self.control and self.control.request(k))
            self.actions[key] = button
            line.addWidget(button, 1)
        self.arm_state = QWidget()
        fields = QGridLayout(self.arm_state)
        fields.setContentsMargins(0, 0, 0, 0)
        fields.setHorizontalSpacing(5)
        fields.setVerticalSpacing(2)
        fields.setColumnStretch(1, 1)
        fields.setColumnStretch(3, 2)
        self.arm_values = {}
        for i, title in enumerate(('控制权', '遥控运动', '驱动', '运动许可')):
            row, column = divmod(i, 2)
            name = QLabel(title + '：')
            value = QLabel()
            value.setTextFormat(Qt.PlainText)
            value.setWordWrap(True)
            value.setAccessibleName(title)
            for offset, widget in enumerate((name, value)):
                widget.setAlignment(Qt.AlignLeft | Qt.AlignTop)
                fields.addWidget(widget, row, column * 2 + offset)
            self.arm_values[title] = value
        self.arm_reason = label('', 'hint')
        self.arm_reason.setTextFormat(Qt.PlainText)
        self.arm_reason.setWordWrap(True)
        fields.addWidget(self.arm_reason, 2, 0, 1, 4)
        box.addWidget(self.arm_state)
        box.addStretch(1)
        self.arm_mode_label = label('', 'hint')
        box = section(cards, 1, 1, '机械臂  /  运动控制', self.arm_mode_label)
        self.key_grid(box, ['n' + k for k in '7894561230'] + ['ndot', 's'], 3)
        box = section(cards, 2, 1, '机械臂  /  调速与停止')
        line = QHBoxLayout()
        box.addLayout(line)
        speeds = QVBoxLayout()
        line.addLayout(speeds, 1)
        self.sliders = {}
        for key, title, hint in [
                ('arm', 'TCP速度', '调节遥控时末端的平移 / 旋转速度，不是单个关节的转速。'),
                ('grip', '夹爪', '调节下一次开合的 SDK 速度指令；100% 为驱动配置上限。')]:
            text = QLabel()
            slider = QSlider(Qt.Horizontal)
            text.setToolTip(hint)
            slider.setToolTip(hint)
            slider.setRange(10, 100)
            slider.setFocusPolicy(Qt.NoFocus)
            slider.valueChanged.connect(lambda v, t=text, name=title: t.setText(f'{name}   {v}%'))
            slider.setValue(DEFAULT_TCP_PERCENT if key == 'arm' else 100)
            self.sliders[key] = slider
            speeds.addWidget(text)
            speeds.addWidget(slider)
        self.stop_button(line, 'nenter', '急停:Enter')
        box = section(cards, 3, 1, '机械臂  /  反馈')
        self.detail = QLabel('--')
        self.detail.setWordWrap(True)
        box.addWidget(self.detail)
        self.render()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        # Use the same workspace dimension for both rows, independent of footer text.
        height = max(30, min(46, min(self.width(), self.height()) // 24))
        px = min(18, 14 + (height - 30) // 3)
        if self.status_font_px != px:
            self.status_font_px = px
            self.base_state.setStyleSheet(f'font-size:{px}px;')
            self.base_hint.setStyleSheet(f'font-size:{px - 2}px;')
            self.arm_state.setStyleSheet(
                f'QLabel {{font-size:{px}px;}} QLabel#hint {{font-size:{px - 2}px;}}')
        for button in (self.base_on, self.base_off, *self.actions.values()):
            if button.minimumHeight() != height:
                button.setFixedHeight(height)

    def key_grid(self, layout, keys, cols):
        grid = QGridLayout()
        grid.setSpacing(3)
        layout.addLayout(grid)
        for i, key in enumerate(keys):
            cap = ChassisKey() if key in BASE_KEYS or key in SPEED_KEYS else TeleopButton(keycap=True)
            if key in SPEED_KEYS:
                cap.pressed.connect(lambda k=key: self.down(('mouse', k), k))
                cap.released.connect(lambda k=key: self.up(('mouse', k)))
            else:
                cap.setAttribute(Qt.WA_TransparentForMouseEvents)
            cap.setEnabled(key not in ('n1', 'n7'))
            self.caps[key] = cap
            grid.addWidget(cap, i // cols, i % cols)

    def stop_button(self, layout, key, title):
        control = StopControl(title)
        layout.setStretch(0, 2)
        layout.addWidget(control, 1)
        button = control.button
        button.setAccessibleName(('底盘软件' if key == 'space' else '机械臂软件') + title)
        button.setToolTip('小键盘 Enter，不是主键盘回车' if key == 'nenter' else '空格键')
        button.pressed.connect(lambda: self.down(('mouse', key), key))
        button.released.connect(lambda: self.up(('mouse', key)))
        self.caps[key] = button

    def start(self):
        if self.transport:
            return
        self.transport_error = ''
        try:
            if QApplication.platformName() == 'xcb':
                from Xlib.display import Display
                self.display = Display()
            self.transport = self.factory()
            self.control = TeleopControl(self.transport.client)
            self.chassis = ChassisGate(self.transport.chassis_port, self.base_event, self.base_speed)
            self.base_hint.hide()
            QApplication.instance().installEventFilter(self)
            self.render()
            self.timer.start()
        except Exception as exc:
            self.transport_error = f'遥控不可用：{exc}'
            self.stop()

    def stop(self):
        self.timer.stop()
        QApplication.instance().removeEventFilter(self)
        self.held.clear()
        try:
            try:
                if self.chassis:
                    self.chassis.disable('退出遥控页')
            finally:
                if self.transport:
                    self.transport.close()
        finally:
            self.transport = self.control = None
            self.chassis = None
            if self.display:
                self.display.close()
                self.display = None
            self.render()

    def base_event(self, message):
        self.base_hint.setText(message)
        self.base_hint.show()
        print('[底盘遥控] ' + message, flush=True)

    def set_base_gate(self, enabled):
        if not self.chassis:
            return
        if enabled and self.base_reserved():
            self.base_event('导航任务正在使用底盘')
            return
        try:
            if enabled:
                self.chassis.enable()
            else:
                self.chassis.disable()
        except Exception as exc:
            self.stop()
            self.base_event(f'遥控中断：{exc}')
        self.render()

    def down(self, physical, key):
        if self.control and physical not in self.held:
            if key not in self.held.values():
                if key in CHASSIS_KEYS:
                    self.chassis.press(key)
                else:
                    self.control.press(key)
            self.held[physical] = key
            self.render()

    def up(self, physical):
        key = self.held.pop(physical, None)
        if self.control and key and key not in self.held.values():
            self.control.input.release(key)
            self.chassis.release(key)
            self.render()

    def set_upper(self, upper):
        if upper != self.upper:
            self.chassis.keys.clear()
            self.upper = upper

    def eventFilter(self, obj, event):
        if not self.control:
            return False
        kind = event.type()
        if kind == QEvent.ApplicationDeactivate or (kind == QEvent.WindowDeactivate and obj is self.window()):
            self.control.neutral()
            self.chassis.stop()
            self.chassis.release('space')
            self.held.clear()
            self.render()
        if (kind not in (QEvent.KeyPress, QEvent.KeyRelease)
                or QApplication.activeWindow() is not self.window() or QApplication.activeModalWidget()):
            return False
        mask = event.nativeModifiers()
        upper = bool(mask & 2) ^ bool(event.modifiers() & Qt.ShiftModifier)
        key = decode(event, upper)
        physical = event.nativeScanCode() or (event.key(), bool(event.modifiers() & Qt.KeypadModifier))
        if not key and physical not in self.held:
            return False
        if not event.isAutoRepeat():
            if kind == QEvent.KeyPress:
                self.set_upper(upper)
                self.down(physical, key)
            else:
                self.up(physical)
        return True

    def tick(self):
        try:
            if self.display:
                # X11 round trip on the command thread: frozen SSH must not keep jogging.
                mask = self.display.screen().root.query_pointer().mask
                self.set_upper(bool(mask & 2) ^ bool(mask & 1))
            self.control.input.set_arm_scale(self.sliders['arm'].value() / 100)
            self.control.gripper_percent = self.sliders['grip'].value()
            now = time.monotonic()
            if now - self.control.last_tick > .2:
                self.chassis.disable('界面响应超时，请重新使能')
            self.control.tick(now)
            self.chassis.tick()
            self.render()
        except Exception as exc:
            self.transport_error = f'遥控中断：{exc}。请检查连接后重新进入本页。'
            self.stop()

    def render(self):
        c = self.control
        s = c.status if c else {}
        owns = bool(c and c.client.owns())
        mode = c.input.mode if c else 'XYZ'
        held = set(self.held.values())
        self.base_title.setText('横移模式 · 大写' if self.upper else '转向模式 · 小写')
        self.arm_mode_label.setText('平移 · XYZ' if mode == 'XYZ' else '旋转 · RPY')
        for i, key in enumerate(BASE_KEYS):
            symbol = UPPER[key] if self.upper else key
            self.caption(key, symbol + '\n' + (STRAFE if self.upper else NORMAL)[i])
            self.caps[key].setDown(key in held or UPPER[key] in held)
        for key, title in zip('qwezxc', ('两者+', '线速+', '角速+', '两者−', '线速−', '角速−')):
            self.caption(key, f'{key}\n{title}')
            self.caps[key].setDown(key in held)
        for key, cap in self.caps.items():
            if key in BASE_KEYS or key in ('q', 'w', 'e', 'z', 'x', 'c'):
                continue
            if key not in ('space', 'nenter'):
                symbol = {'ndot': '.', 's': 'S'}.get(key, key[-1])
                self.caption(key, symbol + '\n' + (f'{mode} 切换' if key == 's' else key_function(key, mode)))
            cap.setDown(key in held)
        self.actions['claim'].setEnabled(bool(c and c.can_claim()))
        self.actions['release'].setEnabled(owns)
        gate = self.chassis
        base_enabled = bool(gate and gate.enabled)
        self.caps['space'].setEnabled(base_enabled)
        self.base_on.setEnabled(bool(gate and not base_enabled and not self.base_reserved()))
        self.base_off.setEnabled(base_enabled)
        self.base_state.setText('键盘控制：已使能' if base_enabled else '键盘控制：已失能')
        for widget, value in zip(self.speed_values, (f'{self.base_speed.linear:.3f} m/s',
                                                     f'{self.base_speed.linear:.3f} m/s',
                                                     f'{self.base_speed.angular:.3f} rad/s')):
            if widget.text() != value:
                widget.setText(value)
        owner = ('本窗口' if owns else '其他窗口' if s.get('owner') else '未获取') if s else '--'
        phase = c.phase if c else 'idle'
        motion = (self.transport_error or '驱动未连接或反馈超时' if not s
                  else '驱动不支持分区停止，请更新 arm_control' if 'base_only' not in s
                  else '停止失败，请检查实机' if not s.get('stop_ok', True)
                  else '本次启动为只读模式' if not s.get('allow_motion')
                  else '正在申请' if phase in ('claim', 'claim_ack')
                  else '正在使能' if phase in ('enable_ack', 'enabling')
                  else '等待确认停稳' if phase in ('stop', 'stop_ack', 'settle')
                  else '正在释放' if phase == 'release_ack' else c.reason if phase == 'fault'
                  else '可遥控' if c.allowed() else '可申请' if c.can_claim()
                  else '请松开停止键' if 'nenter' in held else '暂不可申请')
        driver = ('模拟' if s.get('mock') else '实车') if s else '无反馈'
        permission = ('允许运动' if s.get('allow_motion') else '只读') if s else '--'
        for title, value in (('控制权', owner), ('遥控运动', motion), ('驱动', driver), ('运动许可', permission)):
            if self.arm_values[title].text() != value:
                self.arm_values[title].setText(value)
        reason = c.reason if c and c.reason != motion else ''
        self.arm_reason.setText(reason or '')
        self.arm_reason.setVisible(bool(reason))
        self.arm_state.setToolTip(s.get('message', ''))
        self.caps['nenter'].setEnabled(owns)
        if not s or 'base_only' not in s:
            self.detail.setText('控制器反馈：--')
            return
        fb = s.get('feedback') or {}
        if not fb.get('connected') or not 0 <= time.monotonic() - fb.get('received', 0) <= .5:
            fb = {}
        joints = ' / '.join(f'{degrees(v):.0f}' for v in fb.get('joints', [])) or '--'
        self.detail.setText(pose_text(fb, s['mock']) + f'\n关节 °：{joints}\n'
                            f'模式 {mode}   错误 {fb.get("error", "--")}   警告 {fb.get("warning", "--")}')

    def caption(self, key, text):
        if self.caps[key].text() != text:
            self.caps[key].setText(text)
