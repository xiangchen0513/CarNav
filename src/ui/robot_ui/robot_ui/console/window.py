import os
import signal
import sys

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QFrame, QHBoxLayout, QMainWindow, QMessageBox,
    QPushButton, QScrollArea, QSizePolicy, QStackedWidget, QVBoxLayout, QWidget,
)

from .status_rail import StatusRail
from .experiments_page import ExperimentsPage
from .hardware_page import HardwarePage, label
from .session import HardwareSession
from .map_tasks import MapTasks
from .map_page import MapPage
from .teleop_page import TeleopPage


STYLE = """
QWidget { color: #253832; background: #f4f4ed; font: 14px "Noto Sans CJK SC"; }
QFrame#rail, QFrame#rail QLabel { background: #173a33; color: #c1d8c7; }
QLabel#brand { font-size: 19px; font-weight: bold; }
QPushButton { background: #e6ebe1; border: 1px solid #b8c6b6; padding: 6px 12px; border-radius: 4px; }
QPushButton:hover { background: #d8e6d6; }
QPushButton:disabled { color: #849289; background: #e8ebe5; border-color: #d6ddd3; }
QPushButton#nav { text-align: left; background: #173a33; color: #c7d6c9; border: none; padding: 10px; }
QPushButton#nav:checked { background: #335a4e; color: white; border-left: 3px solid #bee577; }
QPushButton#nav:disabled { color: #829c90; }
QPushButton#nav[compact="true"] { padding: 2px 10px; }
QLabel#pageTitle { font-size: 28px; font-weight: bold; }
QLabel#phase, QLabel#section { color: #285543; font-weight: bold; }
QLabel#hint, QLabel#command { color: #596c61; font-size: 12px; }
QFrame#card, QFrame#card QCheckBox, QFrame#card QLabel { background: #fcfcf7; }
QFrame#card { border: 1px solid #cfdbcd; border-radius: 6px; }
QCheckBox { spacing: 8px; padding: 2px 0; }
QPushButton#primary:enabled { background: #245846; color: white; border-color: #245846; }
QPlainTextEdit { background: #fcfcf7; border: 1px solid #cfdbcd; padding: 6px; font-size: 12px; }
QFrame#status, QFrame#status QLabel { background: #e9eee5; }
QLabel#device { font-weight: bold; }
"""


class ConsoleWindow(QMainWindow):
    def __init__(self, session=None):
        super().__init__()
        self.setWindowTitle('移动机械臂控制台')
        self.resize(1160, 740)
        self.setMinimumSize(820, 540)
        self.setStyleSheet(STYLE)
        self.closing = False
        self.session = session if session is not None else HardwareSession(self)
        root = QWidget()
        self.setCentralWidget(root)
        shell = QHBoxLayout(root)
        shell.setSpacing(0)
        shell.setContentsMargins(0, 0, 0, 0)
        rail = QFrame()
        rail.setObjectName('rail')
        rail.setFixedWidth(126)
        self.nav_rail = rail
        nav = QVBoxLayout(rail)
        nav.setContentsMargins(9, 20, 9, 16)
        brand = label('移动机械臂\n控制台', 'brand')
        brand.setAlignment(Qt.AlignCenter)
        nav.addWidget(brand)
        self.pages = QStackedWidget()
        self.group = QButtonGroup(self)
        self.hardware = HardwarePage()
        self.tasks = MapTasks(self.session)
        self.teleop = TeleopPage(base_reserved=lambda: self.tasks.mode == 'navigation')
        def scroll_page(widget):
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setFrameShape(QFrame.NoFrame)
            scroll.setWidget(widget)
            return scroll

        self.teleop_scroll = scroll_page(self.teleop)
        self.mapping = MapPage('mapping', self.tasks)
        self.navigation = MapPage('navigation', self.tasks)
        self.map_scroll = scroll_page(self.mapping)
        self.nav_scroll = scroll_page(self.navigation)
        self.experiments = ExperimentsPage()
        for title, page, enabled, compact in (
                ('硬件管理', scroll_page(self.hardware), True, False),
                ('遥控', self.teleop_scroll, True, False),
                ('建图', self.map_scroll, True, False),
                ('导航', self.nav_scroll, True, False),
                ('自主抓取', None, False, False),
                ('测试', self.experiments, True, True)):
            if page is None:
                page = label(title + '\n模块尚未接入', 'section')
                page.setAlignment(Qt.AlignCenter)
            index = self.pages.addWidget(page)
            button = QPushButton(title if compact else f'{index + 1:02d}\n{title}')
            button.setObjectName('nav')
            button.setCheckable(True)
            self.group.addButton(button, index)
            button.setEnabled(enabled)
            button.setChecked(index == 0)
            if compact:
                button.setProperty('compact', True)
                button.setFixedHeight(32)
            else:
                button.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            nav.addWidget(button, 0 if compact else 1)
        self.group.idClicked.connect(self.pages.setCurrentIndex)
        self.pages.currentChanged.connect(self._switch_teleop)
        self.status = StatusRail()
        shell.addWidget(rail)
        shell.addWidget(self.pages, 1)
        shell.addWidget(self.status)
        self.hardware.start_requested.connect(self.session.start)
        self.hardware.stop_requested.connect(self._request_stop)
        self.hardware.config_changed.connect(self.refresh)
        self.session.activity.connect(self.hardware.add_event)
        self.session.detail.connect(self.hardware.pending.append)
        self.session.updated.connect(self.refresh)
        self.session.process.exited.connect(lambda _: self.hardware.motion.setChecked(False))
        self.hardware.add_event('工作台已打开，尚未启动设备。')
        self.image_timer = QTimer(self)
        self.image_timer.timeout.connect(self.refresh_images)
        self.image_timer.start(160)
        self.refresh()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'status'):
            area = self.centralWidget().contentsRect()
            self.status.fit_workspace(area.width(), area.height(), self.nav_rail.width())

    def refresh_images(self):
        self.status.show_images(self.session.monitor.preview(self.status.preview_size()))

    def _switch_teleop(self, index):
        current = self.pages.widget(index)
        if current is not self.map_scroll:
            self.mapping.footer.disable()
        if current is not self.nav_scroll:
            self.navigation.footer.disable()
        if current is self.teleop_scroll:
            self.teleop.start()
        else:
            self.teleop.stop()
        if current is self.map_scroll:
            self.mapping.entered()
        if current is self.nav_scroll:
            self.navigation.entered()

    def refresh(self):
        self.hardware.render(self.session)
        self.status.show_states(self.session.states)
        self.mapping.render()
        self.navigation.render()

    def _confirm_stop(self):
        if self.tasks.launch.active or self.tasks.writer.active:
            QMessageBox.information(self, '整车仍在使用', '请先停止建图或导航并等待地图保存完成。')
            return False
        reason = self.session.stop_reason()
        if reason:
            self.hardware.add_event(reason)
            return False
        return QMessageBox.question(
            self, '停止整车', '仅停止本窗口启动的驱动。这不是急停。确认机器人已静止？',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes

    def _request_stop(self):
        if self._confirm_stop():
            self.session.stop()

    def closeEvent(self, event):
        if not self.closing:
            self.navigation.footer.disable()
            if self.tasks.writer.active:
                QMessageBox.information(self, '正在保存地图', '请等待保存完成后退出。')
                event.ignore()
                return
            if self.tasks.launch.active:
                page = self.mapping if self.tasks.mode == 'mapping' else self.navigation
                if not self.tasks.launch.stopping:
                    page.request_stop()
                event.ignore()
                if self.tasks.launch.stopping:
                    QTimer.singleShot(250, self.close)
                return
            self.teleop.stop()
            if self.session.process.active and not self.session.process.stopping:
                if not self._confirm_stop() or not self.session.stop():
                    if self.pages.currentWidget() is self.teleop_scroll:
                        self.teleop.start()
                    event.ignore()
                    return
            self.closing = True
            self.image_timer.stop()
            self.centralWidget().setEnabled(False)
            self.session.monitor.stop()
            for page in (self.mapping, self.navigation):
                page.embed.cancel_search()
                page.rviz.stop()
        if (self.session.process.active or self.session.monitor.thread.is_alive() or
                any(p.rviz.active or p.embed.searching for p in (self.mapping, self.navigation))):
            event.ignore()
            QTimer.singleShot(150, self.close)
        else:
            self.session.timer.stop()
            event.accept()


def main():
    if not os.environ.get('DISPLAY'):
        print('DISPLAY 未设置，请在 NUC 的 X11 转发终端运行。', file=sys.stderr)
        return 1
    app = QApplication(sys.argv)
    window = ConsoleWindow()
    signal.signal(signal.SIGINT, lambda *_: window.close())
    window.show()
    return app.exec_()
