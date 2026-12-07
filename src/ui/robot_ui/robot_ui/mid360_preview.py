"""Small Qt/X11 integration trial. No automatic sensor or robot startup."""

import argparse
from collections import deque
import importlib.util
import os
from pathlib import Path
import shutil
import signal
import sys
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication, QFrame, QHBoxLayout, QLabel, QMainWindow, QPlainTextEdit,
    QPushButton, QSplitter, QVBoxLayout, QWidget,
)

from .cloud_monitor import CloudMonitor
from .process_manager import ManagedProcess
from .rviz_embed import RvizEmbed


def commands(config=None):
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    config = Path(config).expanduser() if config else Path(
        get_package_share_directory('livox_ros_driver2')) / 'config/display_point_cloud_ROS2.rviz'
    if not config.is_file():
        raise FileNotFoundError(f'RViz 配置不存在：{config}')
    rviz = Path(get_package_prefix('rviz2')) / 'lib/rviz2/rviz2'
    if not rviz.is_file():
        raise FileNotFoundError(f'RViz 程序不存在：{rviz}')
    ros2 = shutil.which('ros2')
    if not ros2:
        raise RuntimeError('未找到 ros2，请先 source install/setup.bash')
    # Direct RViz executable gives us its exact PID, not a ros2-run wrapper PID.
    return ([ros2, 'launch', 'bringup', 'run_mid360.launch.py', 'use_rviz:=false'],
            [str(rviz), '--display-config', str(config)])


STYLE = '''
QMainWindow, QWidget { background: #17242c; color: #dce7eb;
    font-family: "Noto Sans CJK SC"; font-size: 13px; }
QLabel#heading { font-size: 24px; font-weight: bold; color: #83d7cb; }
QLabel#hint { color: #91a8b2; }
QFrame#card { background: #21343e; border-radius: 5px; }
QFrame#card QLabel { background: transparent; }
QPushButton { background: #304651; border: 1px solid #506873;
    border-radius: 4px; padding: 7px 12px; }
QPushButton:hover { background: #42616c; }
QPushButton:pressed { background: #287e73; }
QPushButton:disabled { background: #20313a; color: #647984; border-color: #304651; }
QPlainTextEdit { background: #102029; border: 1px solid #304651;
    font-family: "DejaVu Sans Mono"; font-size: 11px; }
QSplitter::handle { background: #304651; height: 5px; }
'''


class PreviewWindow(QMainWindow):
    def __init__(self, config=None, software=False, monitor=None):
        super().__init__()
        self.lidar_command, self.rviz_command = commands(config)
        self.software = software
        self.closing = False
        self.close_ready = False
        self.pending_logs = deque(maxlen=1000)
        self.last_monitor_error = ''
        self.setWindowTitle('MID360 / RViz 嵌入验证')
        self.resize(1180, 820)
        self.setMinimumSize(900, 620)
        self.setStyleSheet(STYLE)
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setContentsMargins(18, 14, 18, 14)
        heading = QLabel('MID360 / RViz')
        heading.setObjectName('heading')
        layout.addWidget(heading)
        hint = QLabel('NUC 本地执行 · X11 转发显示 · 打开界面不会自动启动设备')
        hint.setObjectName('hint')
        layout.addWidget(hint)
        controls = QHBoxLayout()
        layout.addLayout(controls)
        self.buttons = {}
        for name, title, callback in (
                ('start_lidar', '启动雷达', self.start_lidar),
                ('stop_lidar', '停止雷达', self.stop_lidar),
                ('start_rviz', '打开 RViz', self.start_rviz),
                ('stop_rviz', '关闭 RViz', self.stop_rviz),
                ('standalone', '独立窗口打开', self.standalone)):
            button = QPushButton(title)
            button.clicked.connect(callback)
            button.setFocusPolicy(Qt.NoFocus)
            controls.addWidget(button)
            self.buttons[name] = button
        controls.addStretch()
        cards = QHBoxLayout()
        layout.addLayout(cards)
        self.cards = {}
        for key, title in (('lidar', '本窗口雷达进程'), ('cloud', '点云接收'),
                           ('rviz', 'RViz 进程'), ('embed', '窗口嵌入')):
            frame = QFrame()
            frame.setObjectName('card')
            box = QVBoxLayout(frame)
            label = QLabel(title)
            label.setObjectName('hint')
            box.addWidget(label)
            value = QLabel('未启动')
            value.setWordWrap(True)
            box.addWidget(value)
            cards.addWidget(frame, 1)
            self.cards[key] = value
        self.notice = QLabel('已有雷达在其他终端运行时，只需打开 RViz；不会接管外部进程。')
        self.notice.setWordWrap(True)
        self.notice.setObjectName('hint')
        layout.addWidget(self.notice)
        splitter = QSplitter(Qt.Vertical)
        layout.addWidget(splitter, 1)
        self.embed = RvizEmbed()
        splitter.addWidget(self.embed)
        log_area = QWidget()
        log_layout = QVBoxLayout(log_area)
        log_layout.setContentsMargins(0, 5, 0, 0)
        log_layout.addWidget(QLabel('运行日志'))
        self.logs = QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setMaximumBlockCount(2000)
        log_layout.addWidget(self.logs)
        splitter.addWidget(log_area)
        splitter.setSizes([480, 170])
        splitter.setCollapsible(0, False)
        splitter.setCollapsible(1, False)
        self.lidar = ManagedProcess('MID360', self)
        self.rviz = ManagedProcess('RViz', self)
        self.monitor = monitor if monitor is not None else CloudMonitor()
        for process in (self.lidar, self.rviz):
            process.output.connect(self.log)
        self.rviz.exited.connect(self.rviz_exited)
        self.embed.message.connect(self.log)
        self.embed.state_changed.connect(lambda text: self.cards['embed'].setText(text))
        self.timer = QTimer(self)
        self.timer.setInterval(200)
        self.timer.timeout.connect(self.refresh)
        self.timer.start()
        self.log('界面已就绪，未启动设备；停止按钮只管理本窗口创建的进程。')
        self.log('点云状态表示本机收到消息，不等于硬件健康、源时间新鲜或 RViz 已成功渲染。')
        if software:
            self.log('RViz 将使用 LIBGL_ALWAYS_SOFTWARE=1；软件渲染可能较慢。')
        self.refresh()

    def log(self, message):
        line = f'{time.strftime("%H:%M:%S")}  {message}'
        self.pending_logs.append(line)
        print(line, flush=True)

    def child_env(self):
        env = dict(os.environ, PYTHONUNBUFFERED='1', QT_QPA_PLATFORM='xcb')
        if self.software:
            env['LIBGL_ALWAYS_SOFTWARE'] = '1'
        return env

    def start_lidar(self):
        state = self.monitor.snapshot()
        if self.closing or self.lidar.active:
            return
        if not state['ready'] or state['error']:
            self.log('尚未完成 ROS 发现检查，暂不启动雷达。')
            return
        if state['publishers']:
            self.log('检测到 /livox/lidar 已有发布者，不重复启动雷达；可直接打开 RViz。')
            return
        self.lidar.start(self.lidar_command, self.child_env())
        self.refresh()

    def stop_lidar(self):
        self.lidar.stop()
        self.refresh()

    def start_rviz(self, _checked=False, embedded=True):
        if self.closing or self.rviz.active or self.embed.searching:
            return
        if embedded and importlib.util.find_spec('Xlib') is None:
            self.log('缺少 python3-xlib，请在 NUC 安装；仍可使用独立窗口。')
            return
        if self.rviz.start(self.rviz_command, self.child_env()):
            if embedded:
                pid = self.rviz.pid
                self.embed.attach(pid, lambda: self.rviz.pid == pid and self.rviz.process.poll() is None)
            else:
                self.embed.detach('RViz 在独立窗口中显示。')
                self.cards['embed'].setText('独立窗口')
        self.refresh()

    def standalone(self):
        if self.closing or self.rviz.stopping:
            return
        if self.rviz.active:
            # Reparenting an already embedded window can be WM-dependent.
            # Restart explicitly rather than promise transparent detachment.
            self.log('请先关闭本窗口的 RViz，再点“独立窗口打开”；不会启动第二份。')
            return
        self.start_rviz(embedded=False)

    def stop_rviz(self):
        self.embed.cancel_search()
        self.cards['embed'].setText('等待 RViz 退出')
        self.rviz.stop()
        self.refresh()

    def rviz_exited(self, code):
        self.embed.detach(f'RViz 已退出（退出码 {code}），可重新打开。')
        self.cards['embed'].setText('未嵌入')

    @staticmethod
    def process_text(process):
        if process.active:
            return '正在停止' if process.stopping else f'运行中 / PID {process.pid}'
        return '未启动' if process.last_code is None else f'已退出 / code {process.last_code}'

    def refresh(self):
        state = self.monitor.snapshot()
        self.cards['lidar'].setText(self.process_text(self.lidar))
        self.cards['rviz'].setText(self.process_text(self.rviz))
        age = None if state['received'] is None else time.monotonic()-state['received']
        if state['error']:
            cloud = '监测失败'
            if state['error'] != self.last_monitor_error:
                self.last_monitor_error = state['error']
                self.log('ROS 点云监测失败：' + state['error'])
        elif age is None:
            cloud = f'等待数据 / 发布者 {state["publishers"]}'
        elif age > 2:
            cloud = f'接收超时 / {age:.1f}s 无新消息'
        else:
            cloud = f'已接收 {state["count"]} 帧 / {state["points"]} 点\nframe: {state["frame"]}'
        self.cards['cloud'].setText(cloud)
        self.buttons['start_lidar'].setEnabled(not self.closing and not self.lidar.active
                                              and state['ready'] and not state['error'] and not state['publishers'])
        self.buttons['stop_lidar'].setEnabled(not self.closing and self.lidar.active and not self.lidar.stopping)
        ready = not self.closing and not self.rviz.active and not self.embed.searching
        self.buttons['start_rviz'].setEnabled(ready)
        self.buttons['standalone'].setEnabled(ready)
        self.buttons['stop_rviz'].setEnabled(not self.closing and self.rviz.active and not self.rviz.stopping)
        if self.pending_logs:
            scrollbar = self.logs.verticalScrollBar()
            at_end = scrollbar.value() >= scrollbar.maximum()-2
            old_value = scrollbar.value()
            self.logs.appendPlainText('\n'.join(self.pending_logs))
            self.pending_logs.clear()
            if not at_end:
                scrollbar.setValue(old_value)
        if self.closing and not self.lidar.active and not self.rviz.active and not self.embed.searching and not self.monitor.active:
            self.close_ready = True
            self.close()

    def closeEvent(self, event):
        if self.close_ready:
            self.timer.stop()
            event.accept()
            return
        event.ignore()
        if self.closing:
            return
        self.closing = True
        self.notice.setText('正在退出：等待本窗口的 RViz、雷达进程和接收线程结束。')
        self.log('关闭请求：仅清理自己启动的进程，不停止外部雷达。')
        self.embed.cancel_search()
        self.rviz.stop()
        self.lidar.stop()
        self.monitor.stop()


def main(args=None):
    parser = argparse.ArgumentParser(description='NUC-local PyQt5 + RViz X11 integration trial')
    parser.add_argument('--rviz-config', help='Override RViz display config; defaults to the existing Livox config')
    parser.add_argument('--software-rendering', action='store_true', help='Opt in to Mesa software rendering for RViz')
    options = parser.parse_args(args)
    if not os.environ.get('DISPLAY'):
        print('DISPLAY 未设置，请先建立可用的 SSH X11 转发。', file=sys.stderr)
        return 1
    os.environ['QT_QPA_PLATFORM'] = 'xcb'
    app = QApplication([sys.argv[0]])
    app.setApplicationName('robot_ui')
    try:
        window = PreviewWindow(options.rviz_config, options.software_rendering)
    except Exception as exc:
        print(f'界面初始化失败：{exc}', file=sys.stderr)
        return 1
    signal.signal(signal.SIGINT, lambda *_: window.close())
    signal.signal(signal.SIGTERM, lambda *_: window.close())
    window.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
