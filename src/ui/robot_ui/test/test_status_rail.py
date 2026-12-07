from types import SimpleNamespace

import numpy as np

from robot_ui.console.diagnostics import DriverEvents
from robot_ui.console.hardware import Health, Snapshot
from robot_ui.console.status_rail import StatusRail


def test_logs_attribute_deduplicate_and_recover():
    events = DriverEvents()
    line = '[整车] [realsense2_camera_node-8] [ERROR] Device or resource busy'
    assert events.feed(line, 1)[0] == 'camera'
    assert events.feed(line, 2) is None
    ok = Health('ok', '数据正常', '')
    assert events.current('camera', ok, Snapshot(received={'color': 3, 'depth': 1})).level == 'bad'
    assert events.current('camera', ok, Snapshot(received={'color': 3, 'depth': 3})) == ok
    assert events.feed('[ERROR] [scan_reprojector.py-6]: process has died [pid 123]', 4)[0] == 'lidar'
    events.feed('[INFO] [livox_ros_driver2_node-4]: process started with pid [1]', 5)
    assert events.current('lidar', ok, Snapshot()).title == '驱动已退出'
    events.feed('[INFO] [scan_reprojector.py-8]: process started with pid [2]', 6)
    assert events.current('lidar', ok, Snapshot()) == ok


def test_preview_independent_and_owned_pixels(app):
    rail = StatusRail()
    rgb = np.full((30, 40, 3), 170, np.uint8)
    frame = SimpleNamespace(revision=1, rgb=rgb)
    rail.show_images({'color': (frame, ''), 'depth': (None, '等待图像')})
    rgb[:] = 0
    color, depth = rail.panes['color'], rail.panes['depth']
    assert color.image.pixelColor(0, 0).red() == 170
    assert depth.image.isNull()
    rail.show_images({'color': (None, '图像超时'), 'depth': (frame, '')})
    assert color.image.isNull() and color.reason == '图像超时'
    assert not depth.image.isNull()
    rail.deleteLater()
