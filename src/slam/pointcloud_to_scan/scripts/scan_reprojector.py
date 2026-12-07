#!/usr/bin/env python3
import math
from typing import Optional

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def rotate_point(x: float, y: float, z: float, qx: float, qy: float,
                 qz: float, qw: float) -> tuple[float, float, float]:
    xx = qx * qx
    yy = qy * qy
    zz = qz * qz
    xy = qx * qy
    xz = qx * qz
    yz = qy * qz
    wx = qw * qx
    wy = qw * qy
    wz = qw * qz

    rx = (1.0 - 2.0 * (yy + zz)) * x + 2.0 * (xy - wz) * y + 2.0 * (xz + wy) * z
    ry = 2.0 * (xy + wz) * x + (1.0 - 2.0 * (xx + zz)) * y + 2.0 * (yz - wx) * z
    rz = 2.0 * (xz - wy) * x + 2.0 * (yz + wx) * y + (1.0 - 2.0 * (xx + yy)) * z
    return rx, ry, rz


class ScanReprojector(Node):
    def __init__(self) -> None:
        super().__init__('scan_reprojector')

        self.declare_parameter('input_scan', '/scan_raw')
        self.declare_parameter('output_scan', '/scan')
        self.declare_parameter('target_frame', 'base_footprint')
        self.declare_parameter('transform_tolerance', 0.05)
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment', 0.00872665)
        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 3.5)
        self.declare_parameter('use_inf', True)

        self.input_scan = self.get_parameter('input_scan').value
        self.output_scan = self.get_parameter('output_scan').value
        self.target_frame = self.get_parameter('target_frame').value
        self.transform_tolerance = float(
            self.get_parameter('transform_tolerance').value
        )
        self.angle_min = float(self.get_parameter('angle_min').value)
        self.angle_max = float(self.get_parameter('angle_max').value)
        self.angle_increment = float(
            self.get_parameter('angle_increment').value
        )
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.use_inf = bool(self.get_parameter('use_inf').value)

        if self.angle_increment <= 0.0:
            raise ValueError('angle_increment must be positive')
        if self.angle_max <= self.angle_min:
            raise ValueError('angle_max must be greater than angle_min')

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        reliable_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=True,
        )
        self.publisher = self.create_publisher(
            LaserScan,
            self.output_scan,
            reliable_qos,
        )
        self.subscription = self.create_subscription(
            LaserScan,
            self.input_scan,
            self.scan_callback,
            sensor_qos,
        )
        self._warned_tf = False

    def lookup_transform(self, scan: LaserScan):
        try:
            return self.tf_buffer.lookup_transform(
                self.target_frame,
                scan.header.frame_id,
                Time.from_msg(scan.header.stamp),
                timeout=Duration(seconds=self.transform_tolerance),
            )
        except TransformException:
            try:
                return self.tf_buffer.lookup_transform(
                    self.target_frame,
                    scan.header.frame_id,
                    Time(),
                    timeout=Duration(seconds=self.transform_tolerance),
                )
            except TransformException as exc:
                if not self._warned_tf:
                    self.get_logger().warn(
                        f'Waiting for TF {self.target_frame} <- '
                        f'{scan.header.frame_id}: {exc}'
                    )
                    self._warned_tf = True
                return None

    def scan_callback(self, scan: LaserScan) -> None:
        transform = self.lookup_transform(scan)
        if transform is None:
            return

        self._warned_tf = False

        bin_count = int(
            math.floor(
                (self.angle_max - self.angle_min) / self.angle_increment
            )
        ) + 1
        empty_value = math.inf if self.use_inf else self.range_max
        ranges = [empty_value] * bin_count

        trans = transform.transform.translation
        rot = transform.transform.rotation

        for index, raw_range in enumerate(scan.ranges):
            if not math.isfinite(raw_range):
                continue
            if raw_range < scan.range_min or raw_range > scan.range_max:
                continue

            raw_angle = scan.angle_min + index * scan.angle_increment
            x = raw_range * math.cos(raw_angle)
            y = raw_range * math.sin(raw_angle)
            rx, ry, rz = rotate_point(
                x,
                y,
                0.0,
                rot.x,
                rot.y,
                rot.z,
                rot.w,
            )
            del rz
            tx = rx + trans.x
            ty = ry + trans.y
            projected_range = math.hypot(tx, ty)

            if projected_range < self.range_min or projected_range > self.range_max:
                continue

            projected_angle = math.atan2(ty, tx)
            if projected_angle < self.angle_min or projected_angle > self.angle_max:
                continue

            out_index = int(
                round((projected_angle - self.angle_min) / self.angle_increment)
            )
            if out_index < 0 or out_index >= bin_count:
                continue
            if projected_range < ranges[out_index]:
                ranges[out_index] = projected_range

        output = LaserScan()
        output.header.stamp = scan.header.stamp
        output.header.frame_id = self.target_frame
        output.angle_min = self.angle_min
        output.angle_max = self.angle_min + (bin_count - 1) * self.angle_increment
        output.angle_increment = self.angle_increment
        output.time_increment = 0.0
        output.scan_time = scan.scan_time
        output.range_min = self.range_min
        output.range_max = self.range_max
        output.ranges = ranges
        self.publisher.publish(output)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = ScanReprojector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
