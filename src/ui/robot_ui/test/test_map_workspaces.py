import os
import time
from dataclasses import replace

import pytest
from PyQt5.QtCore import QObject, Qt, pyqtSignal
from PyQt5.QtTest import QTest

from robot_ui.console.chassis_gate import ChassisGate
from robot_ui.console.hardware import Snapshot
from robot_ui.console.map_page import MapPage, rviz_environment
from robot_ui.console.map_store import commit_map, map_list, map_stem, stage_map
from robot_ui.console.map_tasks import MapTasks


class Process(QObject):
    output = pyqtSignal(str)
    exited = pyqtSignal(int)

    def __init__(self, name, parent):
        super().__init__(parent)
        self.active = self.stopping = False
        self.argv = None

    def start(self, argv):
        assert not self.active
        self.active, self.argv = True, argv
        return True

    def finish(self, code=0):
        self.active = self.stopping = False
        self.exited.emit(code)


class Hardware(QObject):
    activity = pyqtSignal(str)
    detail = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.monitor = self
        self.process = Process('hardware', self)
        now = time.monotonic()
        self.state = Snapshot(ready=True, graph_at=now, received={'scan': now, 'imu': now})

    def snapshot(self):
        return self.state


def test_rviz_does_not_inherit_cv2_qt_plugins(monkeypatch):
    private = '/python/site-packages/cv2/qt/plugins'
    monkeypatch.setenv('QT_QPA_PLATFORM_PLUGIN_PATH', private + ':/custom/qt/plugins')
    monkeypatch.setenv('QT_QPA_FONTDIR', '/python/site-packages/cv2/qt/fonts')
    monkeypatch.setenv('DISPLAY', 'localhost:10.0')
    env = rviz_environment()
    assert env['QT_QPA_PLATFORM_PLUGIN_PATH'] == '/custom/qt/plugins'
    assert 'QT_QPA_FONTDIR' not in env and env['DISPLAY'] == 'localhost:10.0'
    assert os.environ['QT_QPA_PLATFORM_PLUGIN_PATH'].startswith(private)


@pytest.mark.skipif(os.getenv('ROBOT_UI_TEST_MAP_RVIZ') != '1', reason='opt-in native X11/RViz')
def test_native_mapping_rviz_after_camera_import(app, pump):
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and int(os.environ.get('ROS_DOMAIN_ID', '0')) >= 100
    import cv2  # noqa: F401 -- reproduce the camera preview's Qt environment
    hw = Hardware()
    tasks = MapTasks(hw, Process)  # Fake launch; only RViz is real.
    page = MapPage('mapping', tasks)
    assert tasks.start('mapping')
    page.show()
    try:
        page.open_view()
        pump(lambda: page.embed.foreign is not None or not page.rviz.active, timeout=28)
        assert page.embed.foreign is not None and page.rviz.active, page.embed.placeholder.text()
    finally:
        page.embed.cancel_search()
        page.rviz.stop()
        pump(lambda: not page.rviz.active and not page.embed.searching, timeout=12)
        page.close()


def grid(stem):
    stem.with_suffix('.yaml').write_text(f'image: {stem.name}.pgm\n')
    stem.with_suffix('.pgm').write_bytes(b'P5\n1 1\n255\n\0')


def test_map_store_collision_and_names(tmp_path):
    for bad in ('../escape', '', 'map_', 'file.pbstream', 'x;pwd'):
        with pytest.raises(ValueError):
            map_stem(bad)
    staged = stage_map(tmp_path, 'map_613')
    staged.with_suffix('.pbstream').write_bytes(b'pb')
    grid(staged)
    existing = tmp_path / 'map_613.pgm'
    existing.write_bytes(b'keep')
    with pytest.raises(FileExistsError):
        commit_map(staged)
    assert not list(tmp_path.glob('*.pbstream')) and existing.read_bytes() == b'keep'
    assert not map_list(tmp_path)


def test_snapshot_retry_navigation_and_interlocks(app, monkeypatch, tmp_path):
    monkeypatch.setenv('CARNAV_MAP_DIR', str(tmp_path))
    hw = Hardware()
    tasks = MapTasks(hw, Process)
    hw.state = replace(hw.state, nodes={'/cartographer_node'})
    assert not tasks.start('mapping')
    hw.state = replace(hw.state, nodes=set())
    assert tasks.start('mapping') and not tasks.start('navigation')
    assert tasks.launch.argv[-2:] == ['start_basic:=false', 'use_rviz:=false']
    assert not tasks.map_ready()
    hw.state.received['map'] = time.monotonic()
    tasks.save('613')
    staged = tasks.staged
    assert '--include-unfinished-submaps' in tasks.writer.argv
    staged.with_suffix('.pbstream').write_bytes(b'pb')
    tasks.writer.finish()
    assert 'export_map' in tasks.writer.argv
    tasks.writer.finish(1)
    assert tasks.retry and not map_list(tmp_path)
    tasks.launch.finish()
    tasks.save('613')
    assert 'export_map' in tasks.writer.argv and tasks.staged == staged
    grid(staged)
    tasks.writer.finish()
    assert tasks.has_save and not tasks.retry
    path, = map_list(tmp_path)
    hw.state = replace(hw.state, publishers={'cmd_vel'})
    assert not tasks.start('navigation', path)
    hw.state = replace(hw.state, publishers=set())
    assert tasks.start('navigation', path)
    assert tasks.launch.argv[-2:] == [f'map:={path}', f'pbstream:={path.with_suffix(".pbstream")}']
    assert tasks.phase('navigation') != '导航就绪'
    hw.state = replace(hw.state, nav_active=True)
    assert tasks.phase('navigation') == '导航就绪'


def test_mapping_keyboard_loses_focus_without_arm_or_ros(app):
    class Port:
        outputs = []
        def blocker(self):
            return ''
        def open(self):
            pass
        def send(self, values):
            self.outputs.append(values)
        def close(self):
            pass

    hw = Hardware()
    tasks = MapTasks(hw, Process)
    tasks.start('mapping')
    page = MapPage('mapping', tasks)
    page.resize(740, 740)
    page.show()
    page.activateWindow()
    drive = page.footer
    try:
        drive.setFocus()
        app.processEvents()
        assert drive.hasFocus() and page.embed.height() > page.height() * .65
        port = Port()
        drive.gate = ChassisGate(port, lambda _: None, drive.speed)
        drive.gate.enable()
        QTest.keyPress(drive, Qt.Key_I)
        drive.gate.tick()
        assert port.outputs[-1][0] > 0
        page.name.setFocus()
        app.processEvents()
        QTest.keyClicks(page.name, 'indoor')
        assert drive.gate is None and port.outputs[-1] == [0]*3 and page.name.text() == 'indoor'
        assert tasks.launch.active
    finally:
        page.close()


def test_navigation_requires_explicit_map_selection(app, tmp_path, monkeypatch):
    monkeypatch.setenv('CARNAV_MAP_DIR', str(tmp_path))
    stem = tmp_path / 'map_613'
    grid(stem)
    stem.with_suffix('.pbstream').write_bytes(b'pb')
    hw = Hardware()
    page = MapPage('navigation', MapTasks(hw, Process))
    try:
        page.entered()
        assert page.maps.count() == 1 and not page.run.isEnabled()
        page.maps.setCurrentIndex(0)
        page.entered()
        assert page.run.isEnabled() and page.maps.currentData() == stem.with_suffix('.yaml')
    finally:
        page.close()


def test_drive_variants_and_navigation_interlock(app):
    from PyQt5.QtGui import QPalette
    from robot_ui.console.window import STYLE
    hw = Hardware()
    tasks = MapTasks(hw, Process)
    mapping, nav = (MapPage(mode, tasks) for mode in ('mapping', 'navigation'))
    try:
        for page in (mapping, nav):
            page.setStyleSheet(STYLE)
            page.resize(740, 740)
            page.show()
        app.processEvents()
        drive = mapping.footer
        assert drive.stop_control.caption.text() == '急停：SPACE'
        assert drive.stop_button.width() == drive.stop_button.height()
        drive.adjust('w')
        assert [v.text() for v in drive.speed_tiles] == ['0.220 m/s', '0.220 m/s', '0.300 rad/s']
        assert mapping.save.x() - mapping.name.geometry().right() <= 12
        assert mapping.name.maxLength() > 10
        assert mapping.name.palette().color(QPalette.PlaceholderText).name() == '#787e7a'
        mapping.name.setText('lab_613')
        assert mapping.name.palette().color(QPalette.Text).name() == '#253832'
        drive = nav.footer
        assert drive.controls.itemAtPosition(0, 3).widget() is drive.stop_button
        assert drive.controls.itemAtPosition(1, 3).widget() is drive.reading
        assert drive.controls.cellRect(2, 0).height() > 0
        assert drive.available()
        hw.state = replace(hw.state, nodes={'/bt_navigator'})
        assert not drive.available()
        hw.state = replace(hw.state, nodes=set())
        tasks.mode = 'navigation'
        nav.render()
        assert not drive.isEnabled() and not drive.available()
    finally:
        mapping.close()
        nav.close()
