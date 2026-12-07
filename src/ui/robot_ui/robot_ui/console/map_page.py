"""Three-band workspaces; selecting a page never starts a ROS process."""
import os
from collections import deque
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QComboBox, QHBoxLayout, QLabel, QLineEdit, QMessageBox,
                             QPushButton, QVBoxLayout, QWidget)

from ..process_manager import ManagedProcess
from ..rviz_embed import RvizEmbed
from .map_store import map_directory, map_list
from .mapping_drive import MappingDrive


def rviz_environment():
    env = dict(os.environ, QT_QPA_PLATFORM='xcb')
    # The Python cv2 wheel exports its private Qt paths for HighGUI. The native
    # ROS executable uses the system Qt ABI and must not load those plugins.
    for key, directory in (('QT_QPA_PLATFORM_PLUGIN_PATH', 'plugins'), ('QT_QPA_FONTDIR', 'fonts')):
        if key in env:
            paths = [p for p in env[key].split(os.pathsep)
                     if p and Path(p).parts[-3:] != ('cv2', 'qt', directory)]
            if paths:
                env[key] = os.pathsep.join(paths)
            else:
                del env[key]
    return env


class MapPage(QWidget):
    def __init__(self, mode, tasks):
        super().__init__()
        self.mode, self.tasks = mode, tasks
        self.mapping = mode == 'mapping'
        self.title = '建图' if self.mapping else '导航'
        self.rviz = ManagedProcess(self.title + ' RViz', self)
        self.rviz_tail = deque(maxlen=6)
        self.rviz.output.connect(tasks.hardware.detail)
        self.rviz.output.connect(self._capture_output)
        outer = QVBoxLayout(self)
        toolbar = QHBoxLayout()
        outer.addLayout(toolbar)
        self.run = QPushButton()
        self.run.setObjectName('primary')
        self.run.clicked.connect(self.toggle)
        if self.mapping:
            toolbar.addWidget(self.run)
            toolbar.addStretch()
            self.name = QLineEdit()
            toolbar.addWidget(self.name)
            self.name.setPlaceholderText('本次地图名称…')
            self.name.setStyleSheet('QLineEdit[empty="true"] {color:#787e7a;}')
            self.name.textChanged.connect(self._name_style)
            self._name_style('')
            self.name.ensurePolished()
            self.name.setFixedWidth(self.name.fontMetrics().horizontalAdvance('图' * 10) + 10)
            self.name.setMaxLength(68)
            self.save = QPushButton('保存地图')
            self.save.clicked.connect(self.save_map)
            toolbar.addWidget(self.save)
        else:
            self.maps = QComboBox()
            self.maps.setPlaceholderText('请选择地图')
            self.maps.setMinimumContentsLength(9)
            self.maps.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
            toolbar.addWidget(self.maps, 1)
            toolbar.addWidget(self.run)
            tasks.saved.connect(self.reload_maps)
        self.view = QPushButton('打开 RViz')
        self.view.clicked.connect(self.open_view)
        toolbar.addWidget(self.view)
        self.status = QLabel()
        self.status.setObjectName('hint')
        self.status.setWordWrap(True)
        outer.addWidget(self.status)
        self.embed = RvizEmbed()
        self.embed.placeholder.setMinimumSize(240, 150)
        self.embed.placeholder.setWordWrap(True)
        self.embed.placeholder.setTextFormat(Qt.PlainText)
        self.embed.placeholder.setText(f'启动{self.title}后显示 RViz')
        self.embed.message.connect(tasks.hardware.activity)
        outer.addWidget(self.embed, 1)
        self.footer = MappingDrive(tasks, mode)
        self.footer.setFixedHeight(138)
        outer.addWidget(self.footer)
        self.rviz.exited.connect(self._view_exited)
        tasks.ended.connect(self.ended)
        self.render()

    def _name_style(self, text):
        if self.name.property('empty') != (not text):
            self.name.setProperty('empty', not text)
            self.name.style().unpolish(self.name)
            self.name.style().polish(self.name)
            self.name.update()

    def _capture_output(self, line):
        prefix = f'[{self.rviz.name}] '
        if line.startswith(prefix) and line[len(prefix):].strip():
            self.rviz_tail.append(line[len(prefix):][:360])

    def _view_exited(self, code):
        message = f'RViz 已退出（{code}），可单独重开'
        if code and self.tasks.mode == self.mode:
            diagnostic = '\n'.join(self.rviz_tail) or '没有捕获到 RViz 输出'
            message += '\n' + diagnostic
            print(message, flush=True)
        self.embed.detach(message)

    def reload_maps(self):
        selection = self.maps.currentText()
        self.maps.clear()
        try:
            for path in map_list(map_directory()):
                self.maps.addItem(path.stem, path)
            index = self.maps.findText(selection)
            self.maps.setCurrentIndex(index)
        except (ValueError, OSError) as exc:
            self.tasks.note[self.mode] = str(exc)

    def entered(self):
        if not self.mapping and self.tasks.mode != self.mode:
            self.reload_maps()
        self.render()

    def ended(self, mode):
        if self.mode == mode:
            self.footer.disable()
            self.embed.cancel_search()
            self.rviz.stop()
            self.render()

    def toggle(self):
        if self.tasks.mode == self.mode:
            self.request_stop()
        else:
            self.footer.disable()
            if self.tasks.start(self.mode, None if self.mapping else self.maps.currentData()):
                self.open_view()
        self.render()

    def request_stop(self):
        if self.tasks.writer.active or self.tasks.mode != self.mode:
            return
        if self.mapping:
            self.footer.disable()
        warning = ('本次尚未保存地图。' if self.mapping and not self.tasks.has_save else '')
        if QMessageBox.question(self, f'停止{self.title}', warning + '确认底盘已静止并停止当前任务？',
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes:
            self.tasks.launch.stop()

    def save_map(self):
        self.footer.disable()
        self.tasks.save(self.name.text())
        self.render()

    def open_view(self):
        if self.rviz.active or self.embed.searching or self.tasks.mode != self.mode:
            return
        try:
            config = Path(get_package_share_directory('bringup')) / 'rviz' / (self.mode + '.rviz')
            binary = Path(get_package_prefix('rviz2')) / 'lib/rviz2/rviz2'
        except LookupError as exc:
            self.embed.detach(f'无法定位 RViz：{exc}')
            return
        self.rviz_tail.clear()
        if config.is_file() and self.rviz.start([str(binary), '-d', str(config)], rviz_environment()):
            pid = self.rviz.pid
            self.embed.attach(pid, lambda: self.rviz.pid == pid and self.rviz.process.poll() is None)
        else:
            self.embed.detach('RViz 未启动，请检查配置和运行环境后重试')

    def render(self):
        active = self.tasks.mode == self.mode
        saving = self.tasks.writer.active
        self.run.setText(('停止' if active else '启动') + self.title)
        reason = self.tasks.blocker(self.mode) if not active else ''
        self.run.setEnabled((active and not saving and not self.tasks.launch.stopping) or
                            (not active and not reason and (self.mapping or self.maps.currentIndex() >= 0)))
        self.run.setToolTip(reason)
        self.view.setEnabled(active and not self.tasks.launch.stopping and not self.rviz.active and not self.embed.searching)
        if self.mapping:
            self.name.setEnabled(not saving)
            retry = (self.tasks.retry and self.name.text().strip().removeprefix('map_')
                     == self.tasks.staged.name.removeprefix('map_'))
            self.save.setText('重试导出' if retry else '保存地图')
            self.save.setEnabled(not saving and not self.tasks.launch.stopping and
                                 (self.tasks.map_ready() or (retry and self.tasks.mode != 'navigation')))
        else:
            self.maps.setEnabled(not active)
            if self.footer.gate is not None and not active:
                self.run.setEnabled(False)
                self.run.setToolTip('请先失能手动遥控再启动导航')
        self.footer.setEnabled(self.footer.available())
        if not self.mapping:
            self.footer.setToolTip('导航运行时不可手动接管底盘' if active else '')
        self.status.setText(self.tasks.phase(self.mode))
