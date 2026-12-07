import rclpy
from rclpy.node import Node
import os
from .xarm_ros_wrapper import Xarm6
from msg_interfaces.srv import MoveToPose, ControlGripper
from msg_interfaces.msg import GripperPose
from std_srvs.srv import Trigger

class XarmRosControlNode(Node):
    def __init__(self):
        super().__init__("xarm6_control_node")
        self.declare_parameter('xarm_ip', os.environ.get('XARM_IP', '192.168.31.100'))
        self.declare_parameter('auto_home', False)
        self.robot_arm = Xarm6(
            self.get_parameter('xarm_ip').value,
            auto_home=self.get_parameter('auto_home').value,
        )

        self.create_service(MoveToPose, "/arm_goal_pose", self.robot_move)
        self.create_service(ControlGripper, "/gripper_control", self.gripper_control)
        self.create_service(Trigger, "/arm_clear_error", self.clear_error)
        
        self.pose_pub = self.create_publisher(GripperPose, "/arm_pose", 10)
        self.timer = self.create_timer(0.5, self.publish_current_pose) 
        self.get_logger().info("机械臂服务接口已启动")

    def publish_current_pose(self):
        try:
            pose = self.robot_arm.get_current_pose()  # [x, y, z, rx, ry, rz]
            # print(pose)
            x, y, z, rx, ry, rz = pose
            msg =  GripperPose()
            msg.x = x
            msg.y = y
            msg.z = z
            msg.rx = rx
            msg.ry = ry
            msg.rz = rz
            self.pose_pub.publish(msg)
            # self.get_logger().warn("获取当前机械臂姿态失败")
        except Exception as e:
            self.get_logger().error(f"发布机械臂姿态时出错: {str(e)}")

    def robot_move(self, request, response):
        pos = [request.x, request.y, request.z]
        orn = [request.rx, request.ry, request.rz]
        self.get_logger().info(f"收到目标位姿: {pos} + {orn}")
        success, variance, diagnostics = self.robot_arm.move(pos + orn)
        response.success = success
        response.variance = variance
        if success:
            self.get_logger().info(f"移动完成，方差: {variance:.3f}")
        else:
            self.get_logger().error(
                f"移动失败，目标位姿: {pos} + {orn}，请检查 xArm SDK 返回码日志"
            )
            if diagnostics is not None:
                self.get_logger().error(f"xArm 诊断信息: {diagnostics}")
        return response

    def clear_error(self, request, response):
        del request
        try:
            response.success, response.message = self.robot_arm.clear_error()
        except Exception as exc:
            response.success = False
            response.message = f'clear error failed: {exc}'
        if response.success:
            self.get_logger().info(f'Arm error recovery succeeded: {response.message}')
        else:
            self.get_logger().error(f'Arm error recovery failed: {response.message}')
        return response

    def gripper_control(self, request, response):
        distance = request.target_distance
        self.get_logger().info(f"收到夹爪控制命令: {distance:.1f} mm")
        
        success = self.robot_arm.set_gripper_open_distance(distance)
        actual_distance = self.robot_arm.arm.get_gripper_position()[1]

        response.success = success
        response.actual_distance = float(actual_distance)

        if success:
            self.get_logger().info(f"夹爪控制完成，实际开度: {actual_distance:.1f} mm")
        else:
            self.get_logger().error(
                f"夹爪控制失败，目标开度: {distance:.1f} mm，请检查 xArm SDK 返回码日志"
            )

        return response
    
def main():
    rclpy.init()
    node = XarmRosControlNode()
    try:
        rclpy.spin(node)
    finally:
        node.robot_arm.close()
        node.destroy_node()
        rclpy.shutdown()
