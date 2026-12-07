"""Offscreen Qt input through the real command guard, without ROS or devices."""
import time
import uuid
import os

import pytest

from PyQt5.QtCore import QEvent, Qt
from PyQt5.QtGui import QKeyEvent
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QScrollArea

from arm_control.configuration import load_config
from arm_control.mock_backend import MockBackend
from arm_control.motion_guard import MotionGuard
from robot_ui.console.teleop_page import TeleopPage, decode
from robot_ui.console.window import STYLE
from robot_ui.console.chassis_gate import ChassisGate, ChassisPort


def test_full_height_cards_and_small_window_scrolling(app):
    scroll = QScrollArea()
    scroll.setStyleSheet(STYLE)
    scroll.setWidgetResizable(True)
    page = TeleopPage()
    scroll.setWidget(page)
    scroll.show()
    try:
        def measure(height, width=840):
            scroll.resize(width, height)
            app.processEvents()
            cards = page.layout().itemAt(1).layout()
            heights = []
            for row in range(4):
                left, right = [cards.itemAtPosition(row, c).widget().geometry() for c in (0, 1)]
                assert left.top() == right.top() and left.bottom() == right.bottom()
                heights.append(left.height())
            assert left.bottom() == page.height() - page.layout().contentsMargins().bottom() - 1
            for col, (name, caption) in enumerate((('space', '急停:SPACE'), ('nenter', '急停:Enter'))):
                button = page.caps[name]
                stop = button.parentWidget()
                controls = cards.itemAtPosition(2, col).widget().layout().itemAt(1).layout().itemAt(0)
                assert abs(controls.geometry().width() - 2 * stop.width()) <= 3
                assert button.width() == button.height()
                assert button.font().pixelSize() == max(14, button.width() // 4)
                assert stop.rect().contains(button.geometry())
                assert stop.rect().contains(stop.caption.geometry())
                assert button.geometry().bottom() < stop.caption.geometry().top()
                assert stop.caption.text() == caption
            keys = [page.caps[k] for k in ('u', 'q', 's')] + [page.base_on, page.actions['claim']]
            return heights, page.caps['n8'].height(), page.caps['space'].width(), [
                (button.height(), button.font().pixelSize()) for button in keys]

        normal, key, diameter, small_keys = measure(760)
        large, large_key, large_diameter, large_keys = measure(1080, 1280)
        assert all(b > a for a, b in zip(normal, large)) and large_key > key
        assert large_diameter > diameter
        for k in 'uiojklm,.qwezxc':
            button = page.caps[k]
            px = button.description_font().pixelSize()
            assert 14 <= px <= 20 and px < button.font().pixelSize()
            assert abs(px - page.caps['n8'].font().pixelSize()) <= 3
        assert all(h2 > h1 and f2 > f1 for (h1, f1), (h2, f2) in zip(small_keys, large_keys))
        large_button = page.caps['space']
        assert large_diameter <= .78 * large_button.parentWidget().width()
        assert scroll.verticalScrollBar().maximum() == 0
        measure(350)
        assert scroll.verticalScrollBar().maximum() > 0
        assert page.caps['nenter'].size() == page.caps['space'].size()
        assert measure(760)[3] == small_keys
    finally:
        scroll.close()


def test_permission_rows_stay_aligned_when_feedback_wraps(app):
    page = TeleopPage()
    page.setStyleSheet(STYLE)
    page.show()
    try:
        for width, height in ((738, 740), (1358, 1040), (1358, 740), (738, 740)):
            page.resize(width, height)
            for visible in (True, False):
                page.base_hint.setText('未使能：未发现 serial_node 订阅 /cmd_vel，请先启动底盘')
                page.base_hint.setVisible(visible)
                app.processEvents()
                buttons = (page.base_on, page.base_off, *page.actions.values())
                assert len({(b.geometry().top(), b.height(), b.font().pixelSize()) for b in buttons}) == 1
                assert 14 <= page.base_on.font().pixelSize() <= 22
                status_px = 18 if (width, height) == (1358, 1040) else 14
                assert page.base_state.font().pixelSize() == status_px
                assert page.base_hint.font().pixelSize() == status_px - 2
                fields = page.arm_state.layout()
                for col in range(4):
                    top, bottom = (fields.itemAtPosition(r, col).widget() for r in (0, 1))
                    assert top.font().pixelSize() == bottom.font().pixelSize() == status_px
                    assert top.x() == bottom.x() and top.geometry().bottom() < bottom.y()
                pairs = [(page.base_on, page.base_state), (page.actions['claim'], page.arm_state)]
                if visible:
                    pairs.append((page.base_state, page.base_hint))
                for above, below in pairs:
                    gap = below.geometry().top() - above.geometry().bottom() - 1
                    assert gap == below.parentWidget().layout().spacing()
    finally:
        page.close()


class BasePort:
    def __init__(self):
        self.outputs = []
        self.reason = ''
        self.opened = False

    def blocker(self):
        return self.reason

    def open(self):
        self.opened = True

    def send(self, values):
        assert self.opened
        self.outputs.append(values)

    def close(self):
        self.opened = False


class Link:
    def __init__(self):
        config = dict(load_config(), allow_motion=True)
        self.outputs = []
        self.backend = MockBackend(config)
        self.guard = MotionGuard(self.backend, config, self.outputs.append)
        self.session = str(uuid.uuid4())
        self.sequence = 0
        self.client = self
        self.chassis_port = BasePort()
        self.refresh()

    def refresh(self):
        self.guard.tick()
        self.status = dict(self.guard.status(), mock=True)

    def fresh(self):
        return True

    def owns(self):
        return self.status['owner'] == self.session

    def send(self, action, **kwargs):
        self.sequence += 1
        self.guard.command(dict(action=action, seq=self.sequence, session=self.session,
                                sent_at=time.monotonic(), **kwargs))

    def close(self):
        if self.owns():
            self.send('release')


def test_mode_labels_share_heading_rows_and_track_input(app):
    page = TeleopPage(Link)
    page.resize(840, 760)
    page.show()
    page.start()
    page.timer.stop()
    try:
        app.processEvents()
        for mode in (page.base_title, page.arm_mode_label):
            body = mode.parentWidget().layout()
            heading = body.itemAt(0).layout().itemAt(0).widget()
            assert abs(heading.geometry().center().y() - mode.geometry().center().y()) <= 1
            assert heading.geometry().right() < mode.geometry().left()
            assert mode.geometry().right() == mode.parentWidget().contentsRect().right() - body.contentsMargins().right()
        assert page.arm_mode_label.text() == '平移 · XYZ'
        assert '小写' in page.base_title.text()
        old_cap = page.caps['n8'].text()
        page.set_upper(True)
        page.down(1, 's')
        assert page.arm_mode_label.text() == '旋转 · RPY'
        assert page.caps['n8'].text() != old_cap
        assert '横移' in page.base_title.text() and page.caps['j'].text().startswith('J\n')
    finally:
        page.stop()
        page.close()


def test_console_split_shortcuts_with_held_keys(app):
    link = Link()
    page = TeleopPage(lambda: link)
    page.show()
    page.activateWindow()
    app.processEvents()
    page.start()
    page.timer.stop()
    try:
        assert not link.guard.owner
        page.tick()
        page.base_on.click()
        page.actions['claim'].click()
        page.tick()
        page.tick()
        assert 'enable' not in page.actions
        link.guard.enable_operation.join()
        page.tick()
        QTest.keyPress(page, Qt.Key_I)
        QTest.keyPress(page, Qt.Key_8, Qt.KeypadModifier)
        page.tick()
        assert link.chassis_port.outputs[-1][0] > 0 and link.guard.arm[0] > 0
        assert not link.guard.mobile and not link.outputs
        assert page.caps['n8'].isDown() and page.caps['i'].isDown()
        QTest.keyClick(page, Qt.Key_Space)
        page.tick()
        page.tick()
        assert link.chassis_port.outputs[-1] == [0]*3 and link.guard.arm[0] > 0
        QTest.keyRelease(page, Qt.Key_I)
        QTest.keyPress(page, Qt.Key_I)
        QTest.keyClick(page, Qt.Key_Return)
        page.tick()
        assert link.guard.enabled and link.chassis_port.outputs[-1][0] > 0
        QTest.keyClick(page, Qt.Key_Enter, Qt.KeypadModifier)
        page.tick()
        page.tick()
        assert link.chassis_port.outputs[-1][0] > 0 and not link.guard.enabled
        assert link.guard.arm == [0]*6 and link.backend.calls[-1] == 'stop'
        QApplication.sendEvent(page, QEvent(QEvent.WindowDeactivate))
        page.tick()
        assert link.chassis_port.outputs[-1] == [0]*3 and link.owns() and not page.caps['i'].isDown()
        page.caps['space'].click()
        page.tick()
        assert link.chassis_port.outputs[-1] == [0]*3
    finally:
        page.stop()
        page.close()
    assert not link.guard.owner


def test_x11_key_variants():
    def key(code, pad=False, upper=False):
        event = QKeyEvent(QEvent.KeyPress, code, Qt.KeypadModifier if pad else Qt.NoModifier)
        return decode(event, upper)
    assert key(Qt.Key_Return) is None
    assert key(Qt.Key_Enter, True) == 'nenter'
    assert key(Qt.Key_Up, True) == 'n8' and key(Qt.Key_Up) is None
    assert key(Qt.Key_8) is None and key(Qt.Key_8, True) == 'n8'
    assert key(Qt.Key_Comma, upper=True) == '<' and key(Qt.Key_Delete, True) == 'ndot'


def test_both_stops_are_delivered_and_held_enter_blocks_enable(app):
    link = Link()
    page = TeleopPage(lambda: link)
    page.start()
    page.timer.stop()
    try:
        page.tick()
        page.actions['claim'].click()
        page.base_on.click()
        page.tick()
        page.tick()
        link.guard.enable_operation.join()
        page.tick()
        page.down(1, 'i')
        page.down(2, 'n8')
        assert page.sliders['arm'].value() == 50 and page.sliders['grip'].value() == 100
        page.sliders['grip'].setValue(40)
        page.tick()
        assert link.guard.arm[0] == .05 and link.chassis_port.outputs[-1][0] > 0
        page.down(3, 'ndot')
        page.tick()
        assert link.backend.gripper_speed == 2000
        page.sliders['grip'].setValue(100)
        page.down(6, 'n0')
        page.tick()
        assert link.backend.gripper_speed == 5000
        page.down(4, 'nenter')
        page.down(5, 'space')
        for _ in range(3):
            page.tick()
        assert not link.guard.enabled and page.chassis.enabled
        assert link.chassis_port.outputs[-1] == [0]*3 and link.guard.arm == [0]*6
        assert link.backend.calls.count('stop') == 1
        assert not page.actions['claim'].isEnabled()
        # Fresh stationary feedback must confirm the stop before handoff.
        assert link.guard.owner and page.control.phase == 'settle'
        link.backend.last_motion = 0
        page.tick()
        page.tick()
        assert not link.guard.owner and not link.guard.enabling
        assert not page.actions['claim'].isEnabled()
        page.up(4)
        assert page.actions['claim'].isEnabled()
        page.actions['claim'].click()
        page.tick()
        page.tick()
        link.guard.enable_operation.join()
        page.tick()
        assert link.guard.enabled and not any(link.guard.arm)
    finally:
        page.stop()
        page.close()


def test_base_gate_without_arm_feedback(app):
    link = Link()
    link.fresh = lambda: False
    page = TeleopPage(lambda: link)
    page.start()
    page.timer.stop()
    try:
        page.down(1, 'i')
        page.tick()
        assert not link.chassis_port.outputs and '未发送' in page.base_hint.text()
        page.base_on.click()
        page.tick()
        assert link.chassis_port.outputs[-1] == [0]*3
        page.up(1)
        page.down(1, 'i')
        page.tick()
        assert link.chassis_port.outputs[-1][0] > 0 and not link.guard.owner
        page.base_off.click()
        assert not link.chassis_port.opened and link.chassis_port.outputs[-1] == [0]*3
        page.base_on.click()
        page.tick()
        assert link.chassis_port.outputs[-1] == [0]*3
        assert page.arm_values['控制权'].text() == '--'
    finally:
        page.stop()
        page.close()


@pytest.mark.parametrize('block', ['readonly', 'another_owner', 'stale', 'not_connected'])
def test_claim_preconditions(block, app):
    link = Link()
    if block == 'readonly':
        link.guard.config['allow_motion'] = False
    elif block == 'another_owner':
        link.guard.owner = str(uuid.uuid4())
        link.guard.last_input = time.monotonic()
    elif block == 'stale':
        link.fresh = lambda: False
    else:
        original = link.backend.snapshot
        link.backend.snapshot = lambda: dict(original(), connected=False)
    page = TeleopPage(lambda: link)
    page.start()
    page.timer.stop()
    try:
        page.tick()
        assert not page.actions['claim'].isEnabled()
        page.control.request('claim')
        page.tick()
        assert not link.sequence and not link.backend.calls
    finally:
        page.stop()
        page.close()


def test_cancel_claim_before_ack_never_enables(app):
    link = Link()
    page = TeleopPage(lambda: link)
    page.start()
    page.timer.stop()
    try:
        page.tick()
        page.actions['claim'].click()
        page.tick()
        page.control.neutral()
        for _ in range(5):
            page.tick()
        assert not link.guard.owner and 'enable' not in link.backend.calls
    finally:
        page.stop()
        page.close()


def test_failed_enable_shows_reason_and_does_not_retry(app):
    link = Link()
    def fail_enable(cancel):
        raise RuntimeError('mock controller refused')
    link.backend.enable = fail_enable
    page = TeleopPage(lambda: link)
    page.start()
    page.timer.stop()
    try:
        page.tick()
        page.actions['claim'].click()
        page.tick()
        page.down(1, 'n8')
        page.tick()
        link.guard.enable_operation.join()
        for _ in range(3):
            page.tick()
        assert 'mock controller refused' in page.arm_values['遥控运动'].text()
        assert page.control.phase == 'fault' and not link.guard.enabled
        assert not any(link.guard.arm) and link.guard.enable_operation is None
    finally:
        page.stop()
        page.close()


def test_stop_failure_does_not_release_or_offer_claim(app):
    link = Link()
    page = TeleopPage(lambda: link)
    page.start()
    page.timer.stop()
    try:
        page.tick()
        page.actions['claim'].click()
        page.tick()
        page.tick()
        link.guard.enable_operation.join()
        page.tick()
        def fail_stop():
            raise RuntimeError('STOP refused')
        link.backend.stop = fail_stop
        page.down(1, 'nenter')
        page.tick()
        page.tick()
        page.up(1)
        assert link.owns() and not page.control.allowed()
        assert '停止失败' in page.arm_values['遥控运动'].text()
        assert not page.actions['claim'].isEnabled()
    finally:
        page.stop()
        page.close()


def test_base_gate_blocks_conflicts_and_never_auto_resumes():
    port = BasePort()
    gate = ChassisGate(port, lambda _: None)
    port.reason = 'no serial sink'
    gate.enable()
    assert not port.opened
    port.reason = ''
    gate.enable()
    gate.press('i')
    gate.tick()
    assert port.outputs[-1][0] > 0
    port.reason = 'another publisher'
    gate.tick()
    assert not port.opened and port.outputs[-1] == [0]*3
    port.reason = ''
    gate.tick()
    assert not gate.enabled


def test_speed_controls_adjust_setpoints_not_motion(app):
    link = Link()
    page = TeleopPage(lambda: link)
    page.show()
    page.activateWindow()
    app.processEvents()
    page.start()
    page.timer.stop()
    def values():
        return [widget.text() for widget in page.speed_values]
    try:
        assert values() == ['0.200 m/s', '0.200 m/s', '0.300 rad/s']
        QTest.keyClick(page, Qt.Key_W)
        QTest.mouseClick(page.caps['e'], Qt.LeftButton)
        assert not link.chassis_port.outputs
        assert values() == ['0.220 m/s', '0.220 m/s', '0.330 rad/s']
        page.base_on.click()
        page.down(1, 'u')
        page.tick()
        assert link.chassis_port.outputs[-1] == pytest.approx([.22, 0, .33])
        QTest.keyClick(page, Qt.Key_Z)
        page.tick()
        assert link.chassis_port.outputs[-1] == pytest.approx([.198, 0, .297])
        saved = values()
        page.down(2, 'space')
        page.tick()
        assert link.chassis_port.outputs[-1] == [0]*3 and values() == saved
        page.base_off.click()
        page.stop()
        page.start()
        assert values() == saved and not page.chassis.enabled
    finally:
        page.stop()
        page.close()


def test_new_speed_limits_apply_to_planar_norm_and_angular_command():
    from math import hypot
    port = BasePort()
    gate = ChassisGate(port, lambda _: None)
    for _ in range(80):
        gate.press('q')
    gate.enable()
    gate.press('U')
    gate.press('j')
    gate.tick()
    x, y, wz = port.outputs[-1]
    assert hypot(x, y) == pytest.approx(1) and wz == 1
    gate.press('x')
    assert gate.speed.linear == .9 and gate.speed.angular == 1
    gate.press('c')
    assert gate.speed.angular == .9


@pytest.mark.skipif(os.environ.get('ARM_TEST_ROS') != '1', reason='isolated ROS test')
def test_standalone_chassis_ros_endpoint():
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    context = Context()
    rclpy.init(args=[], context=context)
    ui = rclpy.create_node('gate_probe', context=context)
    sink = rclpy.create_node('serial_node', context=context)
    ex = SingleThreadedExecutor(context=context)
    ex.add_node(sink)
    ui.status = None
    port = ChassisPort(ui)
    port.topic = '/gate_test_' + uuid.uuid4().hex + '/cmd_vel'
    gate = ChassisGate(port, lambda _: None)
    received = []

    def wait(check):
        deadline = time.monotonic() + 2
        while not check() and time.monotonic() < deadline:
            ex.spin_once(timeout_sec=.02)
        assert check()

    try:
        gate.enable()
        assert not gate.enabled
        sink.create_subscription(Twist, port.topic, lambda msg: received.append(msg.linear.x), 1)
        wait(lambda: not port.blocker())
        gate.enable()
        wait(lambda: port.pub.get_subscription_count() == 1)
        gate.press('i')
        gate.tick()
        wait(lambda: received and received[-1] == pytest.approx(.2))
        gate.press('w')
        gate.tick()
        wait(lambda: received[-1] == pytest.approx(.22))
        sink.create_publisher(Twist, port.topic, 1)
        wait(lambda: ui.count_publishers(port.topic) == 2)
        gate.tick()
        wait(lambda: received[-1] == 0.)
        assert not gate.enabled and port.pub is None
    finally:
        gate.disable()
        ex.shutdown()
        ui.destroy_node()
        sink.destroy_node()
        context.shutdown()
