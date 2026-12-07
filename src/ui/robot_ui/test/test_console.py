from dataclasses import replace
import time

from PyQt5.QtCore import QObject, pyqtSignal

from robot_ui.console.hardware import Configuration, Snapshot, health, start_blocker
from robot_ui.console.session import HardwareSession
from robot_ui.console.window import ConsoleWindow


class IdleThread:
    def is_alive(self):
        return False


class Monitor:
    thread = IdleThread()

    def __init__(self):
        self.state = Snapshot(ready=True, graph_at=time.monotonic())
        self.closed = False

    def snapshot(self):
        return self.state

    def preview(self, size=None):
        return {key: (None, '等待图像') for key in ('color', 'depth')}

    def stop(self):
        self.closed = True


class Process(QObject):
    output = pyqtSignal(str)
    exited = pyqtSignal(int)
    active = stopping = False
    argv = None

    def start(self, argv):
        self.argv = argv
        self.active = True
        return True

    def stop(self):
        self.active = False
        self.exited.emit(0)


def test_argv_defaults_and_interlocks():
    assert Configuration().command() == ['ros2', 'launch', 'bringup', 'run_mobile_manipulator.launch.py']
    cfg = Configuration(chassis=False, arm=False, motion=True, model='live')
    assert cfg.command()[4:] == ['use_chassis:=false', 'use_imu:=false', 'use_arm:=false', 'arm_model:=live']
    assert 'arm_allow_motion:=true' in Configuration(motion=True).command()


def test_preflight_checks_deselected_devices_and_shared_model():
    state = Snapshot(ready=True, graph_at=10, publishers=frozenset({'cloud'}))
    assert 'MID360' in start_blocker(Configuration(), state, 11)
    assert not start_blocker(Configuration(lidar=False), state, 11)
    assert '整车模型' in start_blocker(Configuration(lidar=False), replace(state, publishers={'description'}), 11)
    assert start_blocker(Configuration(lidar=False), state, 15)


def test_health_partial_dropout_recovery_and_external():
    cfg = Configuration()
    def view(key, times, now, **extra):
        snap = Snapshot(ready=True, graph_at=now, received=times, **extra)
        return health(key, snap, cfg, 10, now, False)
    assert view('lidar', {}, 12).level == 'wait'
    assert view('lidar', {'cloud': 19}, 20).level == 'warn'
    assert view('lidar', {'cloud': 19, 'scan': 19}, 20).level == 'ok'
    assert view('camera', {'color': 19, 'depth': 15}, 20).level == 'warn'
    assert view('imu', {'imu': 11}, 20).title == '数据中断'
    assert view('imu', {'imu': 20}, 20).level == 'ok'
    assert view('arm', {'arm': 20}, 20, arm={'mock': True}).level != 'ok'
    assert view('arm', {'arm': 20}, 20, arm={'feedback': {'received': 20, 'error': 3}, 'sent_at': 20}).level == 'bad'
    assert view('arm', {'joints': 20}, 20).level != 'ok'
    snap = Snapshot(ready=True, graph_at=20, publishers={'imu'}, received={'imu': 20})
    assert '外部' in health('imu', snap, None, 0, 20, False).title


def test_console_lifecycle_and_page_switch(app):
    monitor, process = Monitor(), Process()
    session = HardwareSession(monitor=monitor, process=process)
    window = ConsoleWindow(session)
    page = window.hardware
    try:
        assert process.argv is None and page.start.isEnabled() and not page.motion.isChecked()
        assert page.model.currentText() == '随 xArm 启动配置'
        assert '实机关节姿态' in page.model_hint.text() and page.reason.isHidden()
        monitor.state = replace(monitor.state, publishers={'description'})
        page.start.click()  # Revalidate even if the graph changed before the next UI refresh.
        assert process.argv is None
        monitor.state = replace(monitor.state, publishers=set())
        session.refresh()
        page.checks['arm'].setChecked(False)
        assert '固定姿态' in page.model_hint.text()
        page.model.setCurrentIndex(page.model.findData('live'))
        assert '外部反馈' in page.model_hint.text()
        page.model.setCurrentIndex(page.model.findData('hidden'))
        assert '隐藏' in page.model_hint.text()
        page.start.click()
        assert process.active and 'use_arm:=false' in process.argv and not page.form.isEnabled()
        window.group.button(2).click()
        assert window.pages.currentIndex() == 2 and process.active
        monitor.state = replace(monitor.state, nodes={'/bt_navigator'})
        assert not session.stop() and process.active
        monitor.state = replace(monitor.state, nodes=set())
        assert session.stop() and not process.active and page.form.isEnabled()
        window.close()
        assert monitor.closed
    finally:
        session.timer.stop()
        window.deleteLater()


def test_undervoltage_requires_fresh_servo_subcode():
    def status(pair, **changes):
        feedback = dict(received=20, error=15, servo_faults={'J5': pair})
        feedback.update(changes)
        snap = Snapshot(ready=True, graph_at=20, received={'arm': 20},
                        arm=dict(sent_at=20, feedback=feedback))
        return health('arm', snap, Configuration(), 10, 20, False)
    assert status([1, 40]).title == '关节欠压'
    assert 'J5' in status([0, 40]).detail
    assert status([2, 40]).title == '控制器异常'
    assert status([0, 0], error=40).title == '控制器异常'
    assert status([0, 40], received=15).title == '无有效反馈'
    assert status([0, 40], connected=False).title == '无有效反馈'


def test_navigation_slots_and_placeholders(app):
    process = Process()
    window = ConsoleWindow(HardwareSession(monitor=Monitor(), process=process))
    window.show()
    try:
        buttons = [window.group.button(i) for i in range(6)]
        assert [b.text() for b in buttons] == [
            '01\n硬件管理', '02\n遥控', '03\n建图', '04\n导航', '05\n自主抓取', '测试']
        assert [b.isEnabled() for b in buttons] == [True] * 4 + [False, True]
        for height in (540, 1080):
            window.resize(1160, height)
            app.processEvents()
            heights = [b.height() for b in buttons[:5]]
            assert max(heights) - min(heights) <= 1
            assert buttons[5].height() == 32 < min(heights)
            assert buttons[5].geometry().bottom() == window.nav_rail.contentsRect().bottom() - 16
        for i, page in ((2, window.mapping), (3, window.navigation)):
            buttons[i].click()
            assert window.pages.currentWidget().widget() is page
            assert not page.rviz.active and not window.tasks.launch.active
        buttons[4].click()
        assert window.group.checkedButton() is buttons[3]
        buttons[5].click()
        page = window.experiments
        assert window.pages.currentWidget() is page
        assert page.selector.currentIndex() == -1 and page.stack.count() == 1
        page.selector.setCurrentIndex(1)
        second = page.stack.currentWidget()
        assert second is not page.empty
        page.selector.setCurrentIndex(0)
        assert page.stack.currentWidget() not in (page.empty, second)
        buttons[0].click()
        buttons[5].click()
        page.selector.setCurrentIndex(1)
        assert page.stack.currentWidget() is second and page.stack.count() == 3
        assert not window.tasks.launch.active
        assert process.argv is None
    finally:
        window.close()
        window.deleteLater()


def test_responsive_rgbd_geometry(app):
    window = ConsoleWindow(HardwareSession(monitor=Monitor(), process=Process()))
    window.show()
    def measure(w, h):
        window.resize(w, h)
        app.processEvents()
        rail = window.status
        color, depth = rail.panes.values()
        assert (window.width(), window.height()) == (w, h)
        assert color.size() == depth.size()
        assert color.width() * 3 == color.height() * 4
        assert depth.geometry().bottom() < rail.height()
        assert window.pages.width() >= 440
        return rail.width(), color.width()
    try:
        normal = measure(1160, 740)
        assert abs(normal[0] - 300) <= 12
        large = measure(1920, 1080)
        assert large[0] > normal[0] and large[1] > 320
        short = measure(1920, 540)
        assert short[0] < large[0]
        tall = measure(820, 1100)
        assert tall[0] < normal[0]
        assert measure(1160, 740) == normal
    finally:
        window.close()
        window.deleteLater()
