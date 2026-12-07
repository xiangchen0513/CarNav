import rclpy
import rclpy.duration
from rclpy.node import Node
import yaml
import os
from ament_index_python.packages import get_package_share_directory
import rclpy.time
# String: 字符串消息
from std_msgs.msg import String
from rclpy.timer import Rate
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
# PoseStamped：带时间戳的位姿消息，头部信息（时间戳、坐标系ID）和位姿（位置x,y,z + 四元数方向x,y,z,w）
# Twist：速度控制消息，线速度vx,vy,vz + 角速度vroll,vyaw,vpitch
from geometry_msgs.msg import PoseStamped, Twist
import math
import time
from msg_interfaces.srv import InitPose
from std_srvs.srv import Trigger
import numpy as np
import json
from msg_interfaces.srv import MoveToPose, ControlGripper
from msg_interfaces.msg import GripperPose
from tf_transformations import euler_from_quaternion
from rclpy.executors import SingleThreadedExecutor
import xarm
import cv2.aruco as aruco

# 位姿调整策略（检测失败时的调整策略）
offsets = [  # (dx, dy)
    (0.0,  0.0),  # 原始点
    (0.0, -100.0),
    (0.0, -200.0),
    (0.0, +100.0),
    (0.0, +200.0),
    (-50.0, 0.0),
    (-50.0, -100.0),
    (-50.0, -200.0),
    (+50.0, 0.0),
    (+50.0, -100.0),
    (+50.0, -200.0),
]

# 像素坐标->相机坐标系
# 相机投影模型的逆运算，将像素坐标(u,v)结合深度depth和相机内参K，转换为相机坐标系下的3D坐标
def pixel_to_camera(u, v, depth, K):
    fx = K[0, 0]
    fy = K[1, 1]
    cx = K[0, 2]
    cy = K[1, 2]

    x = (u - cx) * depth / fx
    y = (v - cy) * depth / fy
    z = depth
    return np.array([x, y, z])

# 欧拉角 → 旋转矩阵
def euler2rotm(theta):
    R_x = np.array([[1,         0,                  0                   ],
                    [0,         math.cos(theta[0]), -math.sin(theta[0]) ],
                    [0,         math.sin(theta[0]), math.cos(theta[0])  ]
                    ])
    R_y = np.array([[math.cos(theta[1]),    0,      math.sin(theta[1])  ],
                    [0,                     1,      0                   ],
                    [-math.sin(theta[1]),   0,      math.cos(theta[1])  ]
                    ])         
    R_z = np.array([[math.cos(theta[2]),    -math.sin(theta[2]),    0],
                    [math.sin(theta[2]),    math.cos(theta[2]),     0],
                    [0,                     0,                      1]
                    ])            
    R = np.dot(R_z, np.dot( R_y, R_x ))
    return R

# 笛卡尔坐标 → 齐次变换矩阵
def Cartesian2Homogeneous(Ola_pose):
    # print("Ola_pose", Ola_pose)
    tx, ty, tz = Ola_pose[0], Ola_pose[1], Ola_pose[2]
    rx, ry, rz = Ola_pose[3], Ola_pose[4], Ola_pose[5]


    # 欧拉角（单位：度）→ 弧度后转换为旋转矩阵
    R = euler2rotm([rx / 180 * math.pi, ry / 180 * math.pi, rz / 180 * math.pi])

    # 平移向量（单位 mm → 乘 0.001 变 m）
    T = np.array([[tx], [ty], [tz]])

    # 构建 4x4 齐次变换矩阵
    return np.vstack((np.column_stack([R, T * 0.001]), np.array([0, 0, 0, 1])))


from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion
from rclpy.duration import Duration
import rclpy.time
import threading
from msg_interfaces.srv import InitPose
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from threading import Event
from .server_realsense_tcp import Server_Realsense
from ultralytics import YOLO
import torch
import json
import cv2
import tf2_geometry_msgs 
from geometry_msgs.msg import PointStamped

model_path="/home/xiangchen/CRAIC/src/mycar_yolo/mycar_yolo/runs/detect/train5/weights/best.pt"

detect_things_dict = {"meat"     : 1,
                     "vegetable" : 2,
                     "fruit"    : 3,
                     "beverage" : 4}

detect_things_position = {
                            "meat"     : [3.08, -0.25, 1.57],
                            "vegetable" : [3.65, -0.25, 1.57],
                            "fruit"    : [3.38, -0.25, 1.57],
                            "beverage" : [2.82, -0.25, 1.57]
                        }

class FSMController(Node):
    def __init__(self):
        super().__init__("fsm_ctrl_node")
        pkg_path = get_package_share_directory("robot_controller")
        yaml_path = os.path.join(pkg_path, "config", "waypoints.yaml")
        with open(yaml_path, 'r') as f:
            self.waypoints = yaml.safe_load(f)['waypoints']
        self.current_idx = 0

        # 启动 yolo 检测
        self.yolo_client_  = self.create_client(Trigger, "/run_yolo_detection")
        # 手眼标定参数
        # RealSense相机的内参矩阵，用于像素坐标→相机坐标系转换
        self.cam_intrinsics = np.asarray([[610.18, 0., 314.694], [0., 610.833, 247.336], [0., 0., 1.]])
        # 相机->夹爪的变换矩阵，核心手眼标定结果
        self.T_cam2gripper = np.asarray([[-0.0283228, -0.9995952, -0.00269254, 0.03765696],
                                         [0.99941036, -0.02836966, 0.0193414, -0.04067326],
                                         [-0.01940996, -0.00214315, 0.99980931, -0.14280029],
                                         [0.,          0.,          0.,          1.]])
        
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_50)
        self.parameters = aruco.DetectorParameters()
        
        self.robotpose_sub_ = self.create_subscription(PoseStamped, "/robot_pose_feedback", self.on_robot_pose_received, 10)
        # 发布速度控制命令
        self.cmd_pub_ = self.create_publisher(Twist, "/cmd_vel", 10)
        self.car_pose = (0.0, 0.0, 0.0) 
        # self.nav_goal_client_ = self.create_client(InitPose, "/send_nav_goal")
        
        self.state = "START"
        self.nav_finish_ = False
        self.nav_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # self.create_timer(1.0, lambda: self.get_logger().info("主线程仍在 spin"))

        self.nav_finish_abort = False
        
        self.yolo_success = False

        self.server_realsense = Server_Realsense()
        self.device = torch.device('cuda:0')
        self.model = YOLO(model_path)
        self.detect_thing = None
        dummy = np.zeros((640, 480, 3), dtype=np.uint8)
        _ = self.model(dummy, device=self.device)
        self.get_logger().info("Model preheating completed")
        self.arm_ = xarm.XArmAPI("192.168.31.100")
        self.init_arm_()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        print("开始")

    def init_arm_(self):
        self.arm_.motion_enable(enable=True)
        self.arm_.set_mode(0)
        self.arm_.set_state(state=0)
        self.arm_.set_pause_time(1)


# 臂
    def move_arm_to_target(self, pose):
        if len(pose) == 3:
            pose = np.concatenate([pose, [-180.0, 0.0, 0.0]]) 
        self.arm_.set_position(*pose, speed=100, mvacc=500, wait=True)
        time.sleep(2)

    def get_arm_current_pose(self):
        pose_info = self.arm_.get_position()
        if pose_info[0] == 0:
            return pose_info[1]
        else:
            return 

    def open_gripper(self):
        self.arm_.set_gripper_position(850.0, wait=True)

    def close_gripper(self):
        self.arm_.set_gripper_position(450.0, wait=True)

# 视
    def get_realsense_data(self):
        self.server_realsense.receive()

    def get_depth_at_bbox_center(self, depth_image, bbox, patch_size=5):
        x1, y1, x2, y2 = bbox
        cx = int((x1 + x2) / 2)
        cy = int((y1 + y2) / 2)

        half = patch_size // 2
        h, w = depth_image.shape

        # 防止越界
        x_start = max(cx - half, 0)
        x_end = min(cx + half + 1, w)
        y_start = max(cy - half, 0)
        y_end = min(cy + half + 1, h)

        patch = depth_image[y_start:y_end, x_start:x_end]
        valid = patch[patch > 0]

        if valid.size == 0:
            return -1.0  # 无效深度
        return float(np.median(valid)) / 1000.0  # mm ➝ m

    def call_yolo_detection(self):
        if self.server_realsense.rgb_pic is None or self.server_realsense.dep_pic is None:
            self.yolo_success = False
            return
        self.rgb_image = self.server_realsense.rgb_pic.copy()
        self.depth_image = self.server_realsense.dep_pic.copy()
        results = self.model(self.rgb_image, device=self.device)[0]
        boxes = results.boxes.xyxy.cpu().numpy()
        class_ids = results.boxes.cls.cpu().numpy().astype(int)
        confidences = results.boxes.conf.cpu().numpy()
        names = self.model.names

        if len(boxes) == 0:
            self.yolo_success = False
            return 

        box = boxes[0].astype(int)
        cls_id = class_ids[0]
        conf = confidences[0]
        x1, y1, x2, y2 = box
        cx, cy = int((x1 + x2) / 2), int((y1 + y2) / 2)
        label = f"{names[cls_id]} {conf:.2f}"

        depth_m = self.get_depth_at_bbox_center(self.depth_image, box)
        if depth_m == -1.0:
            return "error depth"

        self.yolo_success = True
        yolo_detect =  json.dumps({
            "class_name": names[cls_id],
            "confidence": float(conf),
            "depth": float(depth_m),
            "center_px": [int(cx), int(cy)],
            "bbox": [int(x1), int(y1), int(x2), int(y2)]
        })
        print(yolo_detect)
        # 可视化 bbox 和中心点
        # cv2.rectangle(self.rgb_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
        # cv2.circle(self.rgb_image, (cx, cy), 5, (255, 0, 0), -1)
        # cv2.putText(self.rgb_image, f"{label} {depth_m:.2f}m", (x1, y1 - 10),
        #             cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        # cv2.imshow("YOLOv8 Detection + Depth", self.rgb_image)
        # cv2.waitKey(1000)
        # cv2.destroyWindow()

        self.rgb_image = None
        self.depth_image = None
        return yolo_detect
    
    def handle_yolo_grasp(self, yolo_result):
        arm_current_pose = self.get_arm_current_pose()
        if arm_current_pose is None:
            self.get_logger().warn("尚未收到机械臂末端位姿，无法完成坐标转换")
            return
        try:
            RT_obj2cam = np.identity(4)
            # 相机->夹爪
            RT_cam2gri = self.T_cam2gripper.copy()
            RT_cam2gri[:3, 3] *= 1000

            
            result = json.loads(yolo_result)
            cls = result["class_name"]
            conf = result["confidence"]
            depth = result["depth"]
            cx, cy = result["center_px"]

            self.get_logger().info(f"检测到目标: {cls} ({conf:.2f}) @ ({cx}, {cy}) depth: {depth:.3f} m")
            # 物体->相机
            pt_cam = pixel_to_camera(cx, cy, depth, self.cam_intrinsics)
            RT_obj2cam[:3, 3] = np.array(pt_cam) * 1000
            # 夹爪->底座
            RT_gripper2base = Cartesian2Homogeneous(arm_current_pose)
            RT_gripper2base[:3, 3] *= 1000
            # 物体->底座
            RT_obj2base = RT_gripper2base.dot(RT_cam2gri.dot(RT_obj2cam))
            # 先移动到前方，防止直接过去发生碰撞
            target_xyz = RT_obj2base[:3, 3]
            target_xyz_up = target_xyz.copy()
            target_xyz_up[2] += 50
            target_xyz_up = np.concatenate([target_xyz_up, [-180.0, -0.0, 0.0]])
            self.move_arm_to_target(target_xyz_up)
            target_xyz = np.concatenate([target_xyz, [-180.0, -0.0, 0.0]])
            self.move_arm_to_target(target_xyz)
            self.close_gripper()
            self.detect_thing = cls
        except Exception as e:
            self.get_logger().error(f"YOLO 处理异常: {str(e)}")
                    
    def try_yolo_detection_with_adjustments(self):
        for dx, dy in offsets:
            target_pose = (400.0 + dx, dy, 460.0, -180, -20.0, 0.0)
            self.move_arm_to_target(target_pose)
            try:
                result = self.call_yolo_detection()
                
                if result == "error depth":
                    result = self.call_yolo_detection()
                elif result is None:
                    self.get_logger().warning(f"YOLO 检测失败")
                else:
                    self.yolo_success = True
                    self.handle_yolo_grasp(result)
                    break
                print(result)
            except Exception as e:
                self.get_logger().error(f"YOLO 检测异常: {e}")
                continue

    def call_aruco_detection(self):
        if self.server_realsense.rgb_pic is None or self.server_realsense.dep_pic is None:
            self.yolo_success = False
            return
        self.rgb_image = self.server_realsense.rgb_pic.copy()
        self.depth_image = self.server_realsense.dep_pic.copy()
        gray = cv2.cvtColor(self.rgb_image, cv2.COLOR_BGR2GRAY)
        marker_corners, marker_ids, rejected_candidates = aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)
        if marker_ids is None:
            return
        if marker_ids is not None:
                for i in range(len(marker_ids)):
                    marker_id = marker_ids[i][0]  # 取出真正的 int 值
                    if marker_id == detect_things_dict[self.detect_thing]:
                        print(f"检测到目标 ArUco ID: {marker_id}")
                        corners = marker_corners[i][0]  # 如果你后续还需要角点
                        print(f"检测到目标 corner: {corners}")
                        break

        x1, x2 = np.min(corners[:, 0]), np.max(corners[:, 0])
        y1, y2 = np.min(corners[:, 1]), np.max(corners[:, 1])
        bbox = (x1, y1, x2, y2)
        cx = int((x1 + x2) / 2)
        cy = int((y1 + y2) / 2)

        depth_m = self.get_depth_at_bbox_center(self.depth_image, bbox)
        if depth_m == -1.0:
            return "error depth"
        
        aruco_result = json.dumps({
            "class_name": int(marker_id),
            "depth": float(depth_m),
            "center_px": [int(cx), int(cy)],
            "bbox": [int(x1), int(y1), int(x2), int(y2)]
        })
        self.rgb_image = None
        self.depth_image = None
        return aruco_result

    def handle_aruco_place(self, aruco_result):
        arm_current_pose = self.get_arm_current_pose()
        if arm_current_pose is None:
            self.get_logger().warn("尚未收到机械臂末端位姿，无法完成坐标转换")
            return
        try:
            RT_obj2cam = np.identity(4)
            RT_cam2gri = self.T_cam2gripper.copy()
            RT_cam2gri[:3, 3] *= 1000

            
            result = json.loads(aruco_result)
            cls = result["class_name"]
            depth = result["depth"]
            cx, cy = result["center_px"]
            self.get_logger().info(f"检测到目标: {cls} (({cx}, {cy}) depth: {depth:.3f} m")
            pt_cam = pixel_to_camera(cx, cy, depth, self.cam_intrinsics)
            RT_obj2cam[:3, 3] = np.array(pt_cam) * 1000
            RT_gripper2base = Cartesian2Homogeneous(arm_current_pose)
            RT_gripper2base[:3, 3] *= 1000
            RT_obj2base = RT_gripper2base.dot(RT_cam2gri.dot(RT_obj2cam))
            # 先移动到前方，防止直接过去发生碰撞
            target_xyz = RT_obj2base[:3, 3]
            target_xyz_up = target_xyz.copy()
            target_xyz_up[2] += 200
            target_xyz_up[0] += 100
            target_xyz_up = np.concatenate([target_xyz_up, [-180.0, -50.0, 0.0]])
            self.move_arm_to_target(target_xyz_up)
            self.open_gripper()
        except Exception as e:
            self.get_logger().error(f"YOLO 处理异常: {str(e)}")

    def try_aruco_detection_with_adjustments(self):
        
        for dx, dy in offsets:
            target_pose = (400.0 + dx, dy, 460.0, -180, -20.0, 0.0)
            self.move_arm_to_target(target_pose)
            try:
                result = self.call_aruco_detection()
                if result == "error depth":
                    result = self.call_yolo_detection()
                elif result is None:
                    self.get_logger().warning(f"ARUCO 检测失败")
                else:
                    self.handle_aruco_place(result)
                    break
                print(result)
            except Exception as e:
                self.get_logger().error(f"ARUCO 检测异常: {e}")
                continue


    # def handle_yolo_response(self, future):
    #     if not hasattr(self, "latest_arm_pose") or self.latest_arm_pose is None:
    #         self.get_logger().warn("尚未收到机械臂末端位姿，无法完成坐标转换")
    #         return
    #     response = future.result()
    #     self.open_close_gripper(False)
    #     try:
    #         RT_obj2cam = np.identity(4)
    #         RT_cam2gri = self.T_cam2gripper.copy()
    #         RT_cam2gri[:3, 3] *= 1000

    #         if not response.success:
    #             self.get_logger().error(f"YOLO 检测失败: {response.message}")
    #             self.yolo_success = False

    #         elif response.success:
    #             result = json.loads(response.message)
    #             cls = result["class_name"]
    #             conf = result["confidence"]
    #             depth = result["depth"]
    #             cx, cy = result["center_px"]

    #             self.get_logger().info(f"检测到目标: {cls} ({conf:.2f}) @ ({cx}, {cy}) depth: {depth:.3f} m")
    #             self.yolo_success = True
    #             pt_cam = pixel_to_camera(cx, cy, depth, self.cam_intrinsics)
    #             RT_obj2cam[:3, 3] = np.array(pt_cam) * 1000
    #             RT_gripper2base = Cartesian2Homogeneous(self.latest_arm_pose)
    #             RT_gripper2base[:3, 3] *= 1000
    #             RT_obj2base = RT_gripper2base.dot(RT_cam2gri.dot(RT_obj2cam))
    #             # 先移动到上方，防止直接过去发生碰撞
    #             target_xyz = RT_obj2base[:3, 3]
    #             target_xyz_up = target_xyz.copy()
    #             target_xyz_up[2] += 50
    #             self.move_arm_to_target(target_xyz_up, is_grasp=False)
    #             time.sleep(5)
    #             self.move_arm_to_target(target_xyz, is_grasp=True)


    #     except Exception as e:
    #         self.get_logger().error(f"YOLO 处理异常: {str(e)}")
    #         self.yolo_success = False
    #     finally:
    #         self.yolo_done_event.set()

    # def call_yolo_detection(self):
    #     if not self.yolo_client_.wait_for_service(timeout_sec=3.0):
    #         self.get_logger().warn("YOLO 服务不可用")
    #         return
    #     self.yolo_done_event.clear()  # 清除事件
    #     request = Trigger.Request()
    #     future = self.yolo_client_.call_async(request)
    #     future.add_done_callback(self.handle_yolo_response)

    # def try_yolo_detection_with_adjustments(self, max_attempts=3):
    #     for attempt in range(max_attempts):
    #         response = self.call_yolo_detection()
    #         if response and response.success:
    #             self.get_logger().info(f"YOLO 检测成功 (第 {attempt+1} 次)")
    #             return True, response
            
    #         self.get_logger().warn(f"YOLO 检测失败 (第 {attempt+1} 次)，尝试机械臂位置微调")
            
    #         for dx, dy in self.offsets:
    #             target_pose = (400.0 + dx, dy, 460.0, -180, -22.0, 0.0)
    #             self.move_arm_to_target(target_pose, False)
    #             time.sleep(0.5)
    #             response = self.call_yolo_detection()
    #             if response and response.success:
    #                 self.get_logger().info("偏移后检测成功")
    #                 return True, response
        
    #     return False, None

# 车
    def on_robot_pose_received(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z

        # 四元数 → 欧拉角
        q = msg.pose.orientation
        roll, pitch, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

        # self.get_logger().info(f"当前位置: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f} rad")
        self.car_pose = (x, y, yaw)

    def compute_distance_to_target(self, target_x, target_y):
        # current_x, current_y, current_yaw = self.car_pose
        # dx = target_x - current_x
        # dy = target_y - current_y
        # dist = math.hypot(dx, dy)  
        # return dist, dx, dy
        
        # 将目标点封装为 PointStamped，坐标系是 map
        target_point = PointStamped()
        target_point.header.stamp = rclpy.time.Time().to_msg()
        target_point.header.frame_id = 'map'
        target_point.point.x = target_x
        target_point.point.y = target_y
        target_point.point.z = 0.0

        try:
            # 转换到 base_link 坐标系
            target_in_base = self.tf_buffer.transform(target_point, 'base_link', timeout=rclpy.duration.Duration(seconds=1.0))

            dx = target_in_base.point.x
            dy = target_in_base.point.y
            dist = math.hypot(dx, dy)

            return dist, dx, dy

        except Exception as e:
            self.get_logger().warn(f"TF 转换失败: {e}")
            return None, 0.0, 0.0

    def get_result_callback(self, future):
        result = future.result()
        print("获取导航结果！！！！！！！！！！！")
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("导航成功")
            self.nav_finish_ = True
        else:
            self.get_logger().warn(f"导航失败，错误码: {result}")
            self.nav_finish_ = False
            self.nav_finish_abort = True

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("导航目标被拒绝")
            return
        
        self.get_logger().info("导航目标被接受")
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def go_to_pose(self, x, y, yaw):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(f"发送导航目标: x={x}, y={y}, yaw={yaw}")
        
        # 发送目标
        send_goal_future = self.nav_action_client.send_goal_async(goal_msg)
        # rclpy.spin_until_future_complete(self, send_goal_future)
        send_goal_future.add_done_callback(self.goal_response_callback)
        # goal_handle = send_goal_future.result()

        # if not goal_handle.accepted:
        #     self.get_logger().warn("导航目标被拒绝")
        #     return False
        
        # self.get_logger().info("导航已被接受")
        # get_result_future = goal_handle.get_result_async()
        # rclpy.spin_until_future_complete(self, get_result_future)
        # result = get_result_future.result()

        # if result.status == GoalStatus.STATUS_SUCCEEDED:
        #     self.get_logger().info("导航成功")
        #     self.nav_finish_ = True
        #     return True
        # else:
        #     self.get_logger().warn(f"导航失败，错误码: {result.error_code}")
        #     return False

    def try_move_car_with_adjustments(self, x, y, yaw):
        dist, dx_robot, dy_robot = self.compute_distance_to_target(x, y)
        print(dist)
        print(self.car_pose)
        while abs(self.car_pose[2] - yaw) > 0.1 or dist > 0.1:
            # self.executor.spin_once(timeout_sec=0.1)
            cmd_vel = Twist()
            if abs(self.car_pose[2] - yaw) > 0.2:
                cmd_vel.angular.z = 0.5 * math.copysign(1.0, yaw - self.car_pose[2])
                # print(f"调整角度，{self.car_pose[2]}, {yaw}, {cmd_vel.angular.z}")
                self.cmd_pub_.publish(cmd_vel)
                continue
            if dist > 0.05:
                vx = dx_robot * 1.5
                vy = dy_robot * 1.5

                # 引入死区补偿逻辑
                if 0 < abs(vx) < 0.1:
                    vx = 0.1 * math.copysign(1.0, vx)
                if 0 < abs(vy) < 0.1:
                    vy = 0.1 * math.copysign(1.0, vy)
                cmd_vel.linear.x = max(min(vx, 0.3), -0.3)
                cmd_vel.linear.y = max(min(vy, 0.3), -0.3)
                # cmd_vel.linear.x = max(min(dx_robot * 1.5, 0.3), -0.3)
                # cmd_vel.linear.y = max(min(dy_robot * 1.5, 0.3), -0.3)
                self.cmd_pub_.publish(cmd_vel)
                print(f"x: {x}, y: {y}, now: {self.car_pose}")
            print(dist)
            dist, dx_robot, dy_robot = self.compute_distance_to_target(x, y)
            
            time.sleep(0.1)
        print("调整完成")
        self.cmd_pub_.publish(Twist())

    def loop_once(self):
        # 初始化机械臂位置
        self.move_arm_to_target((400.0, 0.0, 460.0, -180, -20.0, 0.0))
        
        self.open_gripper()
        
        self.get_logger().info(f"当前机械臂控制完成")

        # 导航到抓取点1
        x, y ,yaw = self.waypoints[self.current_idx]
        print("调用导航服务", self.waypoints[self.current_idx])
        self.go_to_pose(x, y ,yaw)
        while not self.nav_finish_:
            # executor.spin_once(timeout_sec=0.1)
            dist, dx_robot, dy_robot = self.compute_distance_to_target(x, y)
            if self.nav_finish_abort:
                if dist < 0.3:
                    break
            pass
        self.nav_finish_abort = False
        self.get_logger().info(f"当前点导航完成")
        self.nav_finish_ = False
            # 失败处理逻辑
    
    def main_logic(self):
        # 目前在抓取区域前临时点.朝向抓取区域:目标->抓取点
        self.current_idx += 1
        x, y ,yaw = self.waypoints[self.current_idx]
        dist, dx_robot, dy_robot = self.compute_distance_to_target(x, y)
        print(dist)
        print(self.car_pose)
        self.move_arm_to_target((400.0, 0.0, 560.0, -180, -40.0, 0.0))
        
        self.try_move_car_with_adjustments(x, y, yaw)
        self.cmd_pub_.publish(Twist())
        # 在此处进行抓取
        self.try_yolo_detection_with_adjustments()

        print("抓取完成")
        self.move_arm_to_target((400.0, 0.0, 560.0, -180, -40.0, 0.0))
        time.sleep(1)
        # input("第一次抓取")
        # 导航到放置点1
        
        # print("调用导航服务", self.waypoints[self.current_idx])
        # self.go_to_pose(x, y ,yaw)
        # input("执行后退")
        self.houtui()
        self.cmd_pub_.publish(Twist())

        # 目前在抓取区域,目标->临时点
        self.current_idx += 1
        x, y ,yaw = self.waypoints[self.current_idx]
        self.try_move_car_with_adjustments(x, y, yaw)

        # 目前在临时点,朝向放置点: 目标->放置点 
        # self.current_idx += 1
        x, y ,yaw = detect_things_position[self.detect_thing]
        print(self.detect_thing, x, y ,yaw)
        # input()
        self.try_move_car_with_adjustments(x, y, yaw)


        self.get_logger().info(f"到达放置点")
        self.nav_finish_ = False
        self.try_move_car_with_adjustments(x, y, yaw)
        self.try_aruco_detection_with_adjustments()

    def houtui(self):
        cmd_vel = Twist()
        cmd_vel.linear.x = -0.3
        cmd_vel.linear.y = 0.0
        self.cmd_pub_.publish(cmd_vel)
        time.sleep(1)
        self.cmd_pub_.publish(Twist())
        
    def loop(self, executor):
        # 
        
        self.loop_once()

        self.main_logic()
        self.houtui()
        self.current_idx = 0
        self.move_arm_to_target((400.0, 0.0, 560.0, -180, -40.0, 0.0))
        self.open_gripper()
        self.get_logger().info(f"当前机械臂控制完成")

        self.main_logic()
        self.houtui()
        self.current_idx = 0
        self.move_arm_to_target((400.0, 0.0, 560.0, -180, -40.0, 0.0))
        self.open_gripper()
        self.get_logger().info(f"当前机械臂控制完成")

        self.main_logic()
        self.houtui()
        self.current_idx = 0
        self.move_arm_to_target((400.0, 0.0, 560.0, -180, -40.0, 0.0))
        self.open_gripper()
        self.get_logger().info(f"当前机械臂控制完成")

        self.main_logic()
        self.houtui()
        self.current_idx = 0
        self.move_arm_to_target((400.0, 0.0, 560.0, -180, -40.0, 0.0))
        self.open_gripper()
        self.get_logger().info(f"当前机械臂控制完成")

        # 初始化机械臂位置
        self.move_arm_to_target((400.0, 0.0, 560.0, -180, -40.0, 0.0))
        self.open_gripper()

        x, y, yaw = 4.9, 0.07, -1.57
        self.try_move_car_with_adjustments(x, y, yaw)
        time.sleep(1)
        print("完成")

        

def main():
    rclpy.init()
    node = FSMController()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    def run_loop():
        node.loop(executor)

    def run_camera():
        """
    运行相机数据采集
    
    调用节点的 RealSense 数据获取方法，从相机设备获取最新的传感器数据。
    """
    node.get_realsense_data()

    thread1 = threading.Thread(target=run_loop)
    thread1.start()

    thread2 = threading.Thread(target=run_camera)
    thread2.start()

    rclpy.spin(node) 

    # try:
    #     executor.spin()
    # except KeyboardInterrupt:
    #     pass
    # finally:
    #     rclpy.shutdown()
    #     thread.join()

    # rclpy.spin(node)
    # rclpy.shutdown()
