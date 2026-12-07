import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class CartographerOdomBridge(Node):
    def __init__(self) -> None:
        super().__init__('cartographer_odom_bridge')

        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_topic', '/odom')
        self.declare_parameter('publish_rate_hz', 20.0)

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_topic = self.get_parameter('publish_topic').value
        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        publish_period = (
            1.0 / publish_rate_hz if publish_rate_hz > 0.0 else 0.05
        )

        self.publisher = self.create_publisher(
            Odometry,
            self.publish_topic,
            10,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=True,
        )
        self.timer = self.create_timer(publish_period, self.publish_odom)

        self._last_pose = None
        self._last_stamp = None
        self._warned_tf = False

    def _lookup_transform(self) -> TransformStamped | None:
        try:
            return self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                Time(),
            )
        except TransformException:
            return None

    def publish_odom(self) -> None:
        transform = self._lookup_transform()
        if transform is None:
            if not self._warned_tf:
                self.get_logger().warn(
                    f'Waiting for TF {self.odom_frame} -> {self.base_frame}'
                )
                self._warned_tf = True
            return

        self._warned_tf = False

        tf_stamp = Time.from_msg(transform.header.stamp)
        x = transform.transform.translation.x
        y = transform.transform.translation.y
        z = transform.transform.translation.z
        qx = transform.transform.rotation.x
        qy = transform.transform.rotation.y
        qz = transform.transform.rotation.z
        qw = transform.transform.rotation.w
        yaw = quaternion_to_yaw(qx, qy, qz, qw)

        odom_msg = Odometry()
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame
        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.position.z = z
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw

        if self._last_pose is not None and self._last_stamp is not None:
            dt = (tf_stamp - self._last_stamp).nanoseconds / 1e9
            if dt > 1e-6:
                last_x, last_y, last_yaw = self._last_pose
                dx = x - last_x
                dy = y - last_y
                dyaw = normalize_angle(yaw - last_yaw)
                odom_msg.twist.twist.linear.x = (
                    math.cos(last_yaw) * dx + math.sin(last_yaw) * dy
                ) / dt
                odom_msg.twist.twist.linear.y = (
                    -math.sin(last_yaw) * dx + math.cos(last_yaw) * dy
                ) / dt
                odom_msg.twist.twist.angular.z = dyaw / dt

        self._last_pose = (x, y, yaw)
        self._last_stamp = tf_stamp
        odom_msg.header.stamp = transform.header.stamp
        self.publisher.publish(odom_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CartographerOdomBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
