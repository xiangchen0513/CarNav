"""Extract device events from ROS launch output without making log text a heartbeat."""
import re

from .hardware import Health


DEVICES = {
    'serial_node': 'chassis', 'wit_ros2_imu': 'imu', 'livox_ros_driver2_node': 'lidar',
    'pointcloud_to_laserscan_node': 'lidar', 'scan_reprojector.py': 'lidar',
    'control_node': 'arm', 'xarm_ros_node': 'arm', 'realsense2_camera_node': 'camera',
}
PREFIX = re.compile(r'\[([\w.]+)-\d+\]:?\s*(.*)')
ANSI = re.compile(r'\x1b\[[0-9;]*m')


class DriverEvents:
    def __init__(self):
        self.exits = {}
        self.camera_fault = None
        self.last = {}

    def feed(self, line, now):
        match = PREFIX.search(ANSI.sub('', line))
        if not match:
            return
        name, text = match.groups()
        device = DEVICES.get(name)
        if not device:
            return
        if text.startswith('process started with pid'):
            self.exits.pop(name, None)
            return
        if text.startswith(('process has died', 'process has finished cleanly')):
            if name in self.exits:
                return
            self.exits[name] = device
            return device, f'{name} 已退出'
        if device == 'camera' and 'device or resource busy' in text.lower():
            reason = '打开失败：设备被占用'
        elif device == 'camera' and 'device has been disconnected' in text.lower():
            reason = '相机连接已断开'
        elif '[ERROR]' in text or '[FATAL]' in text:
            reason = text.split(']: ')[-1][:140]
            if now - self.last.get(device, float('-inf')) < 10:
                return
            self.last[device] = now
            return device, reason
        else:
            return
        previous = self.camera_fault
        self.camera_fault = reason, now
        if previous is None or previous[0] != reason:
            return device, reason

    def current(self, device, observed, snapshot):
        for name, key in self.exits.items():
            if key == device:
                return Health('bad', '驱动已退出', name)
        if device == 'camera' and self.camera_fault:
            reason, at = self.camera_fault
            if observed.level == 'ok' and all(snapshot.received.get(k, 0) > at for k in ('color', 'depth')):
                self.camera_fault = None
            else:
                return Health('bad', '相机异常', reason)
        return observed
