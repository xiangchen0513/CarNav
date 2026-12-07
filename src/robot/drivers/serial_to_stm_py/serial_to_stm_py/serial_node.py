import rclpy
from rclpy.node import Node
import serial
import struct
from geometry_msgs.msg import Twist
import threading

class SerialNode(Node):
    def __init__(self):
        super().__init__('serial_node')
        serial_port = self.declare_parameter('serial_port', '/dev/chassis_stm32').get_parameter_value().string_value
        baudrate = self.declare_parameter('baudrate', 115200).get_parameter_value().integer_value
        send_period = self.declare_parameter('send_period', 0.02).get_parameter_value().double_value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.2).get_parameter_value().double_value
        self.vxy_deadzone = self.declare_parameter('vxy_deadzone', 0.0).get_parameter_value().double_value
        self.wz_deadzone = self.declare_parameter('wz_deadzone', 0.0).get_parameter_value().double_value

        self.ser = serial.Serial(serial_port, baudrate, timeout=0, write_timeout=0)
        self.get_logger().info(f"串口已打开: {serial_port}, baudrate={baudrate}")
        # 发送控制
        self.send_timer = self.create_timer(send_period, self.send_control_loop)
        self.subscription_cmdvel = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.latest_cmd = Twist()
        self.last_cmd_time = self.get_clock().now()
        self.serial_lock = threading.Lock()
        self.last_cmd_log_time = self.get_clock().now()

    def crc8(self, data: bytes) -> int:
        """
            crc check
        """
        crc = 0
        polynomial = 0x1070 << 3
        for byte in data:
            crc ^= (byte << 8)
            for _ in range(8):
                if crc & 0x8000:
                    crc ^= polynomial
                crc <<= 1
        return (crc >> 8) & 0xFF

    def cmd_callback(self, msg: Twist):
        self.latest_cmd = msg
        self.last_cmd_time = self.get_clock().now()
        now = self.last_cmd_time
        if (now - self.last_cmd_log_time).nanoseconds / 1e9 > 1.0:
            self.get_logger().info(
                f"cmd_vel: vx={msg.linear.x:.3f}, vy={msg.linear.y:.3f}, wz={msg.angular.z:.3f}"
            )
            self.last_cmd_log_time = now
        
    def apply_deadzone_split(self, vx, vy, w):
        """
            Set higher dead zones for vx and vy, while keeping w as default
        """
        return (
            0.0 if abs(vx) < self.vxy_deadzone else vx,
            0.0 if abs(vy) < self.vxy_deadzone else vy,
            0.0 if abs(w) < self.wz_deadzone else w
        )

    def send_control_loop(self):
        """
            send control commond
        """
        now = self.get_clock().now()
        dt = (now - self.last_cmd_time).nanoseconds / 1e9
        # print(dt)
        vx = self.latest_cmd.linear.x
        vy = self.latest_cmd.linear.y
        w = self.latest_cmd.angular.z

        if dt > self.cmd_timeout:
            vx = 0.0
            vy = 0.0
            w = 0.0

        vx, vy, w = self.apply_deadzone_split(vx, vy, w)
  
        header = b'NUCB'
        body = struct.pack('<fff', vx, vy, w)
        # print(body)
        data_len = len(body)
        
        command_code = b'101'
        crc = self.crc8(header + bytes([data_len]) + command_code + body)
        frame = header + bytes([data_len]) + command_code + body + bytes([crc])
        # print(frame)
        with self.serial_lock:
            self.ser.write(frame)

def main(args=None):
    rclpy.init(args=args)
    node = SerialNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
