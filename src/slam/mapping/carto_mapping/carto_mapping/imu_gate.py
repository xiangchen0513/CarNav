from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuGate(Node):
    def __init__(self) -> None:
        super().__init__('imu_gate')

        self.declare_parameter('input_topic', '/imu/data')
        self.declare_parameter('output_topic', '/imu/data_cartographer')
        self.declare_parameter('min_acc_norm', 0.1)
        self.declare_parameter('max_acc_norm', 30.0)

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.min_acc_norm = float(self.get_parameter('min_acc_norm').value)
        self.max_acc_norm = float(self.get_parameter('max_acc_norm').value)

        self.publisher = self.create_publisher(
            Imu,
            self.output_topic,
            qos_profile_sensor_data,
        )
        self.subscription = self.create_subscription(
            Imu,
            self.input_topic,
            self.handle_imu,
            qos_profile_sensor_data,
        )

        self._warned_drop = False
        self._announced_forward = False

    def handle_imu(self, msg: Imu) -> None:
        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)

        if not all(map(math.isfinite, (ax, ay, az))):
            return

        acc_norm = math.sqrt(ax * ax + ay * ay + az * az)
        if acc_norm < self.min_acc_norm or acc_norm > self.max_acc_norm:
            if not self._warned_drop:
                self.get_logger().warn(
                    f'Dropping IMU until valid acceleration is received '
                    f'from {self.input_topic}'
                )
                self._warned_drop = True
            return

        if not self._announced_forward:
            self.get_logger().info(
                f'Forwarding IMU from {self.input_topic} to {self.output_topic}'
            )
            self._announced_forward = True

        self._warned_drop = False
        self.publisher.publish(msg)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = ImuGate()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

