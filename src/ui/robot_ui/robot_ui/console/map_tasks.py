"""Own one mapping/navigation launch, plus the independent snapshot/export job."""
import time

from PyQt5.QtCore import QObject, pyqtSignal

from ..process_manager import ManagedProcess
from .map_store import commit_map, complete_map, map_directory, map_stem, stage_map


class MapTasks(QObject):
    saved = pyqtSignal()
    ended = pyqtSignal(str)

    def __init__(self, hardware, process=ManagedProcess):
        super().__init__(hardware)
        self.hardware = hardware
        self.launch = process('地图任务', self)
        self.writer = process('保存地图', self)
        self.launch.output.connect(hardware.detail)
        self.launch.output.connect(self._launch_line)
        self.writer.output.connect(hardware.detail)
        self.launch.exited.connect(self._ended)
        self.writer.exited.connect(self._written)
        self.mode = self.step = ''
        self.note = {'mapping': '', 'navigation': ''}
        self.started = 0.
        self.has_save = False
        self.staged = None
        self.retry = False
        self.nav_starting = False

    def _launch_line(self, text):
        if self.mode == 'navigation' and '[run_nav] 前置检查通过' in text:
            self.nav_starting = True

    def blocker(self, mode=None):
        snap = self.hardware.monitor.snapshot()
        if self.launch.active or self.writer.active:
            return '请先停止当前任务或等待保存结束'
        if snap.error or not snap.ready or time.monotonic() - snap.graph_at > 3:
            return '等待 ROS 发现'
        if snap.nodes.intersection({'/cartographer_node', '/bt_navigator', '/nav_input_readiness_probe',
                                   '/nav_tf_readiness_probe'}) or 'map' in snap.publishers:
            return '已有建图或导航实例'
        if self.hardware.process.stopping:
            return '整车正在停止'
        if mode == 'navigation' and 'cmd_vel' in snap.publishers:
            return '请先释放现有 /cmd_vel 控制源'
        if any(time.monotonic() - snap.received.get(k, float('-inf')) > 3 for k in ('imu', 'scan')):
            return '请先启动硬件，等待 /scan 与 /imu/data'
        return ''

    def start(self, mode, path=None):
        reason = self.blocker(mode)
        if reason:
            self.note[mode] = reason
            return False
        launch = {'mapping': 'run_slam.launch.py', 'navigation': 'run_nav.launch.py'}[mode]
        args = ['ros2', 'launch', 'bringup', launch, 'start_basic:=false', 'use_rviz:=false']
        if mode == 'navigation':
            if path is None or not complete_map(path):
                self.note[mode] = '请选择完整地图'
                return False
            args.extend(['map:=' + str(path.resolve()), 'pbstream:=' + str(path.with_suffix('.pbstream').resolve())])
        if not self.launch.start(args):
            self.note[mode] = '启动失败，请检查详细日志'
            return False
        self.mode, self.started = mode, time.monotonic()
        self.nav_starting = False
        self.note[mode] = ''
        if mode == 'mapping':
            self.has_save = self.retry = False
            self.staged = None
        return True

    def map_ready(self):
        snap = self.hardware.monitor.snapshot()
        stamp = snap.received.get('map', 0.)
        return self.mode == 'mapping' and not self.launch.stopping and stamp >= self.started and time.monotonic()-stamp < 3

    def phase(self, mode):
        if mode != self.mode:
            return self.note[mode] or self.blocker(mode) or '待启动'
        if self.launch.stopping:
            return '正在停止'
        if mode == 'mapping':
            state = '建图中' if self.map_ready() else '等待 /map'
            return ' · '.join(filter(None, (state, self.step or self.note[mode])))
        snap = self.hardware.monitor.snapshot()
        if snap.nav_active and time.monotonic()-snap.graph_at < 2 and not snap.error:
            return '导航就绪'
        if '/bt_navigator' in snap.nodes:
            return '等待 Nav2 激活'
        if self.nav_starting:
            return '正在启动 Nav2'
        if '/nav_tf_readiness_probe' in snap.nodes or '/cartographer_node' in snap.nodes:
            return '等待定位 TF / Nav2'
        return '等待传感器检查'

    def _ended(self, code):
        mode, self.mode = self.mode, ''
        self.note[mode] = f'任务已退出（{code}）'
        self.ended.emit(mode)

    def save(self, name):
        if self.writer.active or self.mode == 'navigation' or self.launch.stopping:
            return
        try:
            if self.retry and self.staged.name == map_stem(name):
                self._export()
                return
            if self.mode != 'mapping' or not self.map_ready():
                raise ValueError('请等待新鲜 /map 后保存')
            self.staged = stage_map(map_directory(), name)
            self.retry = False
            self.step = '写入快照'
            if not self.writer.start(['ros2', 'run', 'carto_mapping', 'save_pbstream', '--filename',
                                      str(self.staged.with_suffix('.pbstream')), '--include-unfinished-submaps']):
                raise ValueError('无法启动快照程序')
        except (OSError, ValueError) as exc:
            self.step = ''
            self.note['mapping'] = str(exc)

    def _export(self):
        self.step = '导出栅格'
        if not self.writer.start(['ros2', 'run', 'carto_mapping', 'export_map', '--pbstream-file',
                                  str(self.staged.with_suffix('.pbstream')), '--map-filestem', str(self.staged)]):
            self._written(1)

    def _written(self, code):
        step, self.step = self.step, ''
        try:
            if code:
                raise ValueError(f'{step}失败（{code}）')
            if step == '写入快照':
                self.retry = True
                self._export()
                return
            commit_map(self.staged)
            self.retry, self.has_save = False, True
            self.note['mapping'] = '已保存 ' + self.staged.name
            self.saved.emit()
        except (OSError, ValueError) as exc:
            self.note['mapping'] = str(exc) + ('；用原名重试导出' if self.retry else '')
            self.hardware.activity.emit(f'{exc}；暂存位置：{self.staged}')
