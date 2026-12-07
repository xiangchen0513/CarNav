"""Explicit chassis keyboard gate, independent of the arm control lease."""
from dataclasses import dataclass

from arm_teleop.base_input import BINDINGS, SPEED_KEYS, planar_velocity
from geometry_msgs.msg import Twist


@dataclass
class SpeedSettings:
    max_linear = 1.0   # m/s, planar magnitude
    max_angular = 1.0  # rad/s
    linear: float = .2
    angular: float = .3

    def change(self, key):
        linear, angular = SPEED_KEYS[key]
        self.linear = max(.001, min(self.max_linear, self.linear * linear))
        self.angular = max(.001, min(self.max_angular, self.angular * angular))


class ChassisPort:
    topic = '/cmd_vel'

    def __init__(self, node):
        self.node, self.pub = node, None

    def blocker(self):
        # Fail closed if discovery shows another source or no actual serial sink.
        if self.node.count_publishers(self.topic) > int(self.pub is not None):
            return '/cmd_vel 已有其他发布者，请先停止导航或其他遥控'
        sinks = self.node.get_subscriptions_info_by_topic(self.topic)
        if not any(s.node_name == 'serial_node' and s.topic_type == 'geometry_msgs/msg/Twist' for s in sinks):
            return '未发现 serial_node 订阅 /cmd_vel，请先启动底盘'
        if (self.node.status or {}).get('mock'):
            return '当前机械臂为模拟驱动，不接管实车底盘'
        return ''

    def open(self):
        self.pub = self.node.create_publisher(Twist, self.topic, 1)

    def send(self, values):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = values
        self.pub.publish(msg)

    def close(self):
        self.node.destroy_publisher(self.pub)
        self.pub = None


class ChassisGate:
    def __init__(self, port, log, speed=None):
        self.port, self.log = port, log
        self.enabled = False
        self.keys = set()
        self.speed = speed if speed is not None else SpeedSettings()
        self.stop_held = False

    def enable(self):
        if not self.enabled:
            reason = self.port.blocker()
            if reason:
                self.log('未使能：' + reason)
                return
            self.port.open()
            self.enabled = True
            self.keys.clear()
            self.log('底盘键盘已使能，请重新按方向键')

    def disable(self, reason='手动失能'):
        if self.enabled:
            try:
                self.stop()
            finally:
                self.enabled = False
                self.port.close()
            self.log('底盘键盘已失能：' + reason)

    def stop(self):
        self.keys.clear()
        if self.enabled:
            self.port.send([0.] * 3)

    def press(self, key):
        if key == 'space':
            self.stop_held = True
            self.stop()
        elif key in BINDINGS:
            if self.enabled and not self.stop_held:
                self.keys.add(key)
            else:
                self.log(f'按键 {key} 未发送：' + ('空格停止键按住' if self.enabled else '请先在左侧使能控制'))
        elif key in ('k', 'K'):
            self.stop()
        elif key in SPEED_KEYS:
            self.speed.change(key)

    def release(self, key):
        self.keys.discard(key)
        if key == 'space':
            self.stop_held = False

    def tick(self):
        if self.enabled:
            reason = self.port.blocker()
            if reason:
                self.disable(reason)
            else:
                self.port.send(planar_velocity(self.keys, self.speed.linear, self.speed.angular))
