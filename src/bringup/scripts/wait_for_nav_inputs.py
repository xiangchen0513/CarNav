#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan


class NavInputReadinessProbe(Node):
    def __init__(self) -> None:
        super().__init__('nav_input_readiness_probe')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('scan_min_messages', 3)
        self.declare_parameter('imu_min_messages', 10)
        self.declare_parameter('check_period_sec', 1.0)
        self.declare_parameter('timeout_sec', 30.0)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.scan_min_messages = int(
            self.get_parameter('scan_min_messages').value)
        self.imu_min_messages = int(self.get_parameter('imu_min_messages').value)
        self.check_period_sec = float(
            self.get_parameter('check_period_sec').value)
        self.timeout_sec = float(self.get_parameter('timeout_sec').value)

        self.scan_count = 0
        self.imu_count = 0
        self._last_scan_stamp = None
        self._last_imu_stamp = None
        self.exit_code = None
        self._start_monotonic = time.monotonic()

        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self._handle_scan,
            10,
        )
        self.imu_sub = self.create_subscription(
            Imu,
            self.imu_topic,
            self._handle_imu,
            10,
        )

        self.get_logger().info(
            '传感器前置检查已启动，等待雷达和 IMU 真正开始出流。'
        )
        self.get_logger().info(
            f'检查项: {self.scan_topic} >= {self.scan_min_messages} 帧, '
            f'{self.imu_topic} >= {self.imu_min_messages} 帧'
        )
        self.get_logger().info(
            f'检查节奏: 每 {self.check_period_sec:.1f}s 输出一次状态，'
            f'超时 {self.timeout_sec:.1f}s'
        )

        self.timer = self.create_timer(self.check_period_sec, self._tick)

    def _handle_scan(self, msg: LaserScan) -> None:
        self.scan_count += 1
        self._last_scan_stamp = time.monotonic()

    def _handle_imu(self, msg: Imu) -> None:
        self.imu_count += 1
        self._last_imu_stamp = time.monotonic()

    def _missing_items(self) -> list[str]:
        missing: list[str] = []
        if self.scan_count < self.scan_min_messages:
            missing.append(
                f'{self.scan_topic} 收到 {self.scan_count}/{self.scan_min_messages} 帧'
            )
        if self.imu_count < self.imu_min_messages:
            missing.append(
                f'{self.imu_topic} 收到 {self.imu_count}/{self.imu_min_messages} 帧'
            )
        return missing

    def _tick(self) -> None:
        if self.exit_code is not None:
            return

        elapsed = time.monotonic() - self._start_monotonic
        missing = self._missing_items()

        if missing:
            self.get_logger().warn(
                '前置检查未通过，等待中：' + '，'.join(missing)
            )
        else:
            self.get_logger().info(
                f'前置检查通过：scan={self.scan_count} 帧, imu={self.imu_count} 帧，'
                '传感器输入已稳定。'
            )
            self.get_logger().info('前置条件满足，开始启动定位。')
            self.exit_code = 0
            return

        if elapsed >= self.timeout_sec:
            self.get_logger().error(
                f'等待传感器输入超时（{self.timeout_sec:.1f}s），'
                '请检查雷达、IMU、串口节点和 /scan、/imu/data 话题。'
            )
            self.exit_code = 1


def main() -> None:
    rclpy.init()
    node = NavInputReadinessProbe()

    try:
        while rclpy.ok() and node.exit_code is None:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    raise SystemExit(node.exit_code if node.exit_code is not None else 1)


if __name__ == '__main__':
    main()
