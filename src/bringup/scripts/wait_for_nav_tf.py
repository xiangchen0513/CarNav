#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class NavTfReadinessProbe(Node):
    def __init__(self) -> None:
        super().__init__('nav_tf_readiness_probe')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('check_period_sec', 1.0)
        self.declare_parameter('timeout_sec', 30.0)
        self.declare_parameter('stable_checks', 3)

        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.check_period_sec = float(
            self.get_parameter('check_period_sec').value)
        self.timeout_sec = float(self.get_parameter('timeout_sec').value)
        self.stable_checks = int(self.get_parameter('stable_checks').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=True,
        )

        self._start_monotonic = time.monotonic()
        self._consecutive_ok = 0
        self._last_missing = []
        self.exit_code = None

        self.get_logger().info(
            '导航前检查已启动，等待稳定接收 TF 与基础话题。'
        )
        self.get_logger().info(
            f'检查项: {self.map_frame} -> {self.odom_frame}, '
            f'{self.odom_frame} -> {self.base_frame}, '
            f'{self.odom_topic}, {self.scan_topic}'
        )
        self.get_logger().info(
            f'检查节奏: 每 {self.check_period_sec:.1f}s 采样一次，'
            f'超时 {self.timeout_sec:.1f}s，'
            f'连续通过 {self.stable_checks} 次后启动导航。'
        )

        self.timer = self.create_timer(self.check_period_sec, self._tick)

    def _missing_items(self) -> list[str]:
        missing: list[str] = []

        try:
            self.tf_buffer.lookup_transform(
                self.map_frame,
                self.odom_frame,
                Time(),
            )
        except TransformException:
            missing.append(f'TF {self.map_frame} -> {self.odom_frame}')

        try:
            self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                Time(),
            )
        except TransformException:
            missing.append(f'TF {self.odom_frame} -> {self.base_frame}')

        if self.count_publishers(self.odom_topic) <= 0:
            missing.append(f'话题发布者 {self.odom_topic}')

        if self.count_publishers(self.scan_topic) <= 0:
            missing.append(f'话题发布者 {self.scan_topic}')

        return missing

    def _tick(self) -> None:
        if self.exit_code is not None:
            return

        elapsed = time.monotonic() - self._start_monotonic
        missing = self._missing_items()

        if missing:
            self._consecutive_ok = 0
            self._last_missing = missing
            self.get_logger().warn(
                '前置检查未通过，等待中：' + '，'.join(missing)
            )
        else:
            self._consecutive_ok += 1
            self._last_missing = []
            self.get_logger().info(
                f'前置检查通过 {self._consecutive_ok}/{self.stable_checks} 次，'
                'TF 与基础话题已稳定。'
            )

        if self._consecutive_ok >= self.stable_checks:
            self.get_logger().info('前置条件满足，开始启动导航。')
            self.exit_code = 0
            return

        if elapsed >= self.timeout_sec:
            if self._last_missing:
                self.get_logger().error(
                    f'等待导航前置条件超时（{self.timeout_sec:.1f}s），'
                    '未满足项：' + '，'.join(self._last_missing)
                )
            else:
                self.get_logger().error(
                    f'等待导航前置条件超时（{self.timeout_sec:.1f}s），'
                    '但未能稳定通过连续检查。'
                )
            self.exit_code = 1


def main() -> None:
    rclpy.init()
    node = NavTfReadinessProbe()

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
