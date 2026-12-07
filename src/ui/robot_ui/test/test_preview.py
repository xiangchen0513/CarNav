import time
from unittest.mock import Mock

from robot_ui.mid360_preview import PreviewWindow, commands


class FakeMonitor:
    active = False

    def __init__(self):
        self.state = dict(ready=True, error='', publishers=0, received=None,
                          count=0, points=0, frame='')

    def snapshot(self):
        return dict(self.state)

    def stop(self):
        self.active = False


def test_commands_reuse_launch_and_installed_config():
    lidar, rviz = commands()
    assert lidar[1:] == ['launch', 'bringup', 'run_mid360.launch.py', 'use_rviz:=false']
    assert rviz[0].endswith('/lib/rviz2/rviz2')
    assert rviz[-1].endswith('/config/display_point_cloud_ROS2.rviz')


def test_no_autostart_and_external_cloud_is_not_owned(app, pump):
    monitor = FakeMonitor()
    window = PreviewWindow(monitor=monitor)
    window.show()
    assert not window.lidar.active and not window.rviz.active
    window.lidar.start = Mock()
    monitor.state.update(publishers=1, received=time.monotonic(), points=123, count=1, frame='livox_frame')
    window.refresh()
    assert not window.buttons['start_lidar'].isEnabled()
    assert not window.buttons['stop_lidar'].isEnabled()
    assert '123' in window.cards['cloud'].text()
    window.start_lidar()
    window.lidar.start.assert_not_called()
    monitor.state['received'] -= 3
    window.refresh()
    assert '超时' in window.cards['cloud'].text()
    window.close()
    pump(lambda: window.close_ready)


def test_monitor_error_blocks_driver_not_rviz(app, pump):
    monitor = FakeMonitor()
    monitor.state.update(ready=False, error='synthetic failure')
    window = PreviewWindow(monitor=monitor)
    assert not window.buttons['start_lidar'].isEnabled()
    assert window.buttons['start_rviz'].isEnabled()
    assert window.cards['cloud'].text() == '监测失败'
    window.close()
    pump(lambda: window.close_ready)
