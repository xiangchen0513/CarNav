from __future__ import annotations

"""导航任务底层接口。

这个模块负责两类能力：
- 给上层任务编排使用的点位导航接口
- 给近场修正/脱困使用的轻量底盘控制接口

当前设计目标不是“把车停得很准”，而是“把车送到能看见物体、能开始抓取的区域”。
"""

import argparse
import math
import os
import threading
import time
from pathlib import Path

import rclpy
import rclpy.time
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


def _default_waypoint_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'waypoints.yaml',
    )


def _load_waypoints(
    waypoint_file: str,
) -> dict[str, tuple[float, float, float]]:
    waypoint_path = Path(waypoint_file).expanduser()
    if not waypoint_path.is_file():
        raise FileNotFoundError(f'waypoint file not found: {waypoint_path}')

    with waypoint_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    waypoints: dict[str, tuple[float, float, float]] = {}

    # 兼容旧的 list 结构
    raw_list = data.get('waypoints', None)
    if isinstance(raw_list, list):
        for index, waypoint in enumerate(raw_list):
            if not isinstance(waypoint, (list, tuple)) or len(waypoint) != 3:
                raise ValueError(
                    f'invalid waypoint format at index {index} in {waypoint_path}: '
                    f'{waypoint}'
                )
            waypoints[f'waypoint_{index + 1}'] = (
                float(waypoint[0]),
                float(waypoint[1]),
                float(waypoint[2]),
            )

    for section_name in ('main_points', 'qr_points', 'grasp_points'):
        raw_waypoints = data.get(section_name, {})
        if raw_waypoints in (None, {}):
            continue
        if not isinstance(raw_waypoints, dict):
            raise ValueError(
                f'invalid {section_name} format in {waypoint_path}: expected a mapping'
            )

        for name, waypoint in raw_waypoints.items():
            if not isinstance(waypoint, (list, tuple)) or len(waypoint) != 3:
                raise ValueError(
                    f'invalid waypoint format for {name} in {waypoint_path}: {waypoint}'
                )
            waypoints[str(name)] = (
                float(waypoint[0]),
                float(waypoint[1]),
                float(waypoint[2]),
            )

    if not waypoints:
        raise ValueError(f'no waypoints found in {waypoint_path}')

    return waypoints


class NavTask:
    """导航任务底层封装。"""

    def __init__(
        self,
        node: Node,
        waypoint_file: str | None = None,
        map_frame: str = 'map',
        base_frame: str = 'base_footprint',
    ) -> None:
        self.node = node
        self.map_frame = map_frame
        self.base_frame = base_frame
        self.waypoint_file = waypoint_file or _default_waypoint_file()
        self.waypoints = _load_waypoints(self.waypoint_file)
        self._workspace_local_mode = False

        # Nav2 全局导航器
        self.navigator = BasicNavigator()

        # 底盘微调 / 脱困
        self.cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)

        # TF 查询 map -> base_footprint
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _stop_car(self) -> None:
        self.cmd_pub.publish(Twist())

    def _publish_twist_profile(
        self,
        linear_x: float,
        linear_y: float,
        angular_z: float,
        duration_sec: float,
    ) -> None:
        """按分段速度曲线发布 Twist，减少起停时的顿挫感。"""
        if duration_sec <= 0.0:
            raise ValueError('duration_sec must be positive')

        profile = (0.7, 0.9, 1.0, 0.9, 0.7)
        step_sec = duration_sec / len(profile)
        cmd_vel = Twist()

        for scale in profile:
            cmd_vel.linear.x = float(linear_x) * scale
            cmd_vel.linear.y = float(linear_y) * scale
            cmd_vel.angular.z = float(angular_z) * scale
            self.cmd_pub.publish(cmd_vel)
            time.sleep(step_sec)

        self._stop_car()

    def stop(self) -> None:
        """对外急停接口。"""
        self._stop_car()

    def enter_workspace_local_mode(self) -> None:
        """进入工作区局部控制模式。"""
        self._workspace_local_mode = True
        self.node.get_logger().info('已进入工作区局部控制模式，后续仅允许平移。')

    def exit_workspace_local_mode(self) -> None:
        """退出工作区局部控制模式。"""
        self._workspace_local_mode = False
        self.node.get_logger().info('已退出工作区局部控制模式。')

    def is_workspace_local_mode(self) -> bool:
        """查询当前是否处于工作区局部控制模式。"""
        return self._workspace_local_mode

    def wait_for_nav2(self, timeout_sec: float = 60.0) -> None:
        """等待 Nav2 和定位系统进入 active 状态。"""
        self.node.get_logger().info('等待 Nav2 完成启动...')
        done = threading.Event()
        error: list[BaseException] = []

        def _wait_until_active() -> None:
            try:
                self.navigator.waitUntilNav2Active(
                    navigator='bt_navigator',
                    localizer='map_server',
                )
            except BaseException as exc:  # noqa: BLE001
                error.append(exc)
            finally:
                done.set()

        threading.Thread(target=_wait_until_active, daemon=True).start()
        if not done.wait(timeout_sec):
            raise TimeoutError(
                f'Nav2 did not become active within {timeout_sec:.1f} seconds'
            )
        if error:
            raise error[0]
        self.node.get_logger().info('Nav2 已启动完成。')

    def get_point_pose(self, point_name: str) -> tuple[float, float, float]:
        """从 waypoints.yaml 按名字取目标位姿。"""
        pose = self.waypoints.get(point_name)
        if pose is None:
            raise KeyError(f'waypoint "{point_name}" not found in {self.waypoint_file}')
        if pose == (0.0, 0.0, 0.0):
            raise ValueError(
                f'waypoint "{point_name}" is still a placeholder zero pose in '
                f'{self.waypoint_file}'
            )
        return pose

    def get_current_pose(self) -> tuple[float, float, float]:
        """获取当前机器人在 map 下的位姿。"""
        trans = self.tf_buffer.lookup_transform(
            self.map_frame,
            self.base_frame,
            rclpy.time.Time(),
        )
        q = trans.transform.rotation
        current_yaw = self._quaternion_to_yaw(q.x, q.y, q.z, q.w)
        return (
            float(trans.transform.translation.x),
            float(trans.transform.translation.y),
            float(current_yaw),
        )

    def _pose_to_target_tuple(
        self,
        target: str | tuple[float, float, float],
    ) -> tuple[float, float, float]:
        if isinstance(target, str):
            return self.get_point_pose(target)

        if isinstance(target, (tuple, list)) and len(target) == 3:
            return float(target[0]), float(target[1]), float(target[2])

        raise TypeError(
            'target must be a waypoint name or a 3-element pose tuple'
        )

    def get_pose_error(
        self,
        target: str | tuple[float, float, float],
    ) -> tuple[float, float, float]:
        """
        获取当前位姿与目标位姿的误差。

        返回：
        - dx: 目标在 base 坐标系下的前后误差
        - dy: 目标在 base 坐标系下的左右误差
        - dyaw: 目标与当前朝向的角度误差
        """
        target_x, target_y, target_yaw = self._pose_to_target_tuple(target)

        trans = self.tf_buffer.lookup_transform(
            self.map_frame,
            self.base_frame,
            rclpy.time.Time(),
        )
        q = trans.transform.rotation
        current_yaw = self._quaternion_to_yaw(q.x, q.y, q.z, q.w)

        current_x = float(trans.transform.translation.x)
        current_y = float(trans.transform.translation.y)
        delta_x = float(target_x) - current_x
        delta_y = float(target_y) - current_y

        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        dx = cos_yaw * delta_x + sin_yaw * delta_y
        dy = -sin_yaw * delta_x + cos_yaw * delta_y
        dyaw = self._normalize_angle(float(target_yaw) - float(current_yaw))
        return dx, dy, dyaw

    def go_to_pose(self, x: float, y: float, yaw: float, timeout_sec: float = 120.0) -> bool:
        """调用 Nav2 进行全局导航。"""
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = self.map_frame
        goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()
        goal_pose.pose.position.x = float(x)
        goal_pose.pose.position.y = float(y)
        goal_pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal_pose.pose.orientation.w = math.cos(float(yaw) / 2.0)

        self.node.get_logger().info(
            f'Nav2 发起导航: x={x}, y={y}, yaw={yaw}'
        )
        self.navigator.goToPose(goal_pose)

        start_time = time.monotonic()
        while not self.navigator.isTaskComplete():
            if timeout_sec is not None and time.monotonic() - start_time > timeout_sec:
                self.node.get_logger().warn(
                    f'Nav2 导航超时，已超过 {timeout_sec:.1f} 秒，正在取消任务。'
                )
                self.navigator.cancelTask()
                return False
            time.sleep(0.2)

        result = self.navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            self.node.get_logger().info('Nav2 全局导航成功！')
            return True

        self.node.get_logger().warn(f'Nav2 导航失败，状态码: {result}')
        return False

    def nav_to_point(
        self,
        point_name: str,
        timeout_sec: float = 120.0,
        wait_nav2_timeout_sec: float = 60.0,
        wait_nav2: bool = True,
    ) -> bool:
        """
        导航到 waypoints.yaml 中指定名字的点。

        这是给上层任务调用的主入口。
        """
        x, y, yaw = self.get_point_pose(point_name)
        if wait_nav2:
            self.wait_for_nav2(timeout_sec=wait_nav2_timeout_sec)
        self.node.get_logger().info(
            f'nav_to_point: {point_name} -> x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}'
        )
        return self.go_to_pose(x, y, yaw, timeout_sec=timeout_sec)

    def move_relative(
        self,
        dx_m: float,
        dy_m: float,
        duration_sec: float = 1.0,
        max_speed: float = 0.2,
    ) -> None:
        """短距离开环平移，用于近场微调或脱困。"""
        self.node.get_logger().info(
            f'执行相对位移: 前后={dx_m:.3f} m, 左右={dy_m:.3f} m, '
            f'duration={duration_sec:.2f} s'
        )
        cmd_vel = Twist()
        vx = float(dx_m) / float(duration_sec)
        vy = float(dy_m) / float(duration_sec)
        cmd_vel.linear.x = max(min(vx, max_speed), -max_speed)
        cmd_vel.linear.y = max(min(vy, max_speed), -max_speed)
        self._publish_twist_profile(
            cmd_vel.linear.x,
            cmd_vel.linear.y,
            0.0,
            duration_sec,
        )

    def move_xy_only(
        self,
        dx_m: float,
        dy_m: float,
        duration_sec: float = 1.0,
        max_speed: float = 0.2,
    ) -> None:
        """
        工作区局部平移接口。

        只允许前后和横移，不允许旋转。建议在进入工作区后调用。
        """
        self.node.get_logger().info(
            f'工作区平移: 前后={dx_m:.3f} m, 左右={dy_m:.3f} m, '
            f'duration={duration_sec:.2f} s'
        )
        if duration_sec <= 0.0:
            raise ValueError('duration_sec must be positive')

        if not self._workspace_local_mode:
            self.node.get_logger().warn(
                '当前未显式进入工作区局部控制模式，仍然执行平移指令。'
            )

        cmd_vel = Twist()
        vx = float(dx_m) / float(duration_sec)
        vy = float(dy_m) / float(duration_sec)
        cmd_vel.linear.x = max(min(vx, max_speed), -max_speed)
        cmd_vel.linear.y = max(min(vy, max_speed), -max_speed)
        cmd_vel.angular.z = 0.0
        self._publish_twist_profile(
            cmd_vel.linear.x,
            cmd_vel.linear.y,
            0.0,
            duration_sec,
        )

    def move_forward(self, distance_m: float, duration_sec: float = 1.0, max_speed: float = 0.2) -> None:
        """工作区局部前进。"""
        self.move_xy_only(distance_m, 0.0, duration_sec=duration_sec, max_speed=max_speed)

    def move_backward(self, distance_m: float, duration_sec: float = 1.0, max_speed: float = 0.2) -> None:
        """工作区局部后退。"""
        self.move_xy_only(-distance_m, 0.0, duration_sec=duration_sec, max_speed=max_speed)

    def move_left(self, distance_m: float, duration_sec: float = 1.0, max_speed: float = 0.2) -> None:
        """工作区局部左移。"""
        self.move_xy_only(0.0, distance_m, duration_sec=duration_sec, max_speed=max_speed)

    def move_right(self, distance_m: float, duration_sec: float = 1.0, max_speed: float = 0.2) -> None:
        """工作区局部右移。"""
        self.move_xy_only(0.0, -distance_m, duration_sec=duration_sec, max_speed=max_speed)

    def rotate_in_place(self, angular_z: float, duration_sec: float = 0.8) -> None:
        """短距离原地旋转。"""
        if self._workspace_local_mode:
            raise RuntimeError(
                'workspace local mode is active, rotation is not allowed'
            )
        self.node.get_logger().info(
            f'执行原地旋转: angular_z={angular_z:.3f}, duration={duration_sec:.2f} s'
        )
        cmd_vel = Twist()
        cmd_vel.angular.z = float(angular_z)
        self.cmd_pub.publish(cmd_vel)
        time.sleep(duration_sec)
        self._stop_car()

    def backup(self, duration_sec: float = 0.8) -> None:
        """抓取完成或脱困时使用的安全后退。"""
        self.node.get_logger().info('底盘执行安全后退...')
        cmd_vel = Twist()
        cmd_vel.linear.x = -0.25
        self.cmd_pub.publish(cmd_vel)
        time.sleep(duration_sec)
        self._stop_car()

    def fine_align_to_pose(
        self,
        target: str | tuple[float, float, float],
        xy_tol: float = 0.18,
        yaw_tol: float = 0.35,
        max_attempts: int = 2,
        step_time_sec: float = 0.6,
        settle_sec: float = 0.15,
        max_linear_speed: float = 0.15,
        max_angular_speed: float = 0.35,
    ) -> bool:
        """
        轻量近场修正。

        目标不是“对得很准”，而是尽量让摄像头进入可见状态，
        并把停留时间控制在一个很小的预算内。
        """
        if self._workspace_local_mode:
            self.node.get_logger().warn(
                '当前处于工作区局部控制模式，fine_align_to_pose 仍允许旋转并将临时退出该模式。'
            )
            self.exit_workspace_local_mode()

        target_pose = self._pose_to_target_tuple(target)
        self.node.get_logger().info(
            '开始近场修正: '
            f'target=({target_pose[0]:.3f}, {target_pose[1]:.3f}, {target_pose[2]:.3f}), '
            f'xy_tol={xy_tol:.3f}, yaw_tol={yaw_tol:.3f}, '
            f'max_attempts={max_attempts}'
        )

        for attempt in range(1, max(1, int(max_attempts)) + 1):
            try:
                dx, dy, dyaw = self.get_pose_error(target_pose)
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().warn(
                    f'获取位姿误差失败，等待重试: {exc}'
                )
                time.sleep(settle_sec)
                continue

            self.node.get_logger().info(
                f'fine_align attempt {attempt}: dx={dx:.3f}, dy={dy:.3f}, dyaw={dyaw:.3f}'
            )

            if abs(dx) < xy_tol and abs(dy) < xy_tol and abs(dyaw) < yaw_tol:
                self._stop_car()
                return True

            if abs(dyaw) >= yaw_tol:
                angular_z = max(
                    min(0.7 * math.copysign(1.0, dyaw), max_angular_speed),
                    -max_angular_speed,
                )
                self.rotate_in_place(angular_z, duration_sec=step_time_sec)
            else:
                # 近场阶段优先把目标拉进视野，不追求严格对齐。
                vx = max(min(0.6 * dx, max_linear_speed), -max_linear_speed)
                vy = max(min(0.6 * dy, max_linear_speed), -max_linear_speed)

                # 小误差时给一个最小动作，避免“卡在死区”
                if 0.0 < abs(vx) < 0.05:
                    vx = 0.05 * math.copysign(1.0, vx)
                if 0.0 < abs(vy) < 0.05:
                    vy = 0.05 * math.copysign(1.0, vy)

                self.move_relative(
                    vx * step_time_sec,
                    vy * step_time_sec,
                    duration_sec=step_time_sec,
                    max_speed=max_linear_speed,
                )

            time.sleep(settle_sec)

        self._stop_car()
        return False

    def fine_align_to_point(
        self,
        point_name: str,
        **kwargs,
    ) -> bool:
        """按点位名进行轻量近场修正。"""
        return self.fine_align_to_pose(self.get_point_pose(point_name), **kwargs)

    def fine_align_yaw_and_lateral_to_pose(
        self,
        target: str | tuple[float, float, float],
        y_tol: float = 0.08,
        yaw_tol: float = 0.25,
        max_attempts: int = 4,
        step_time_sec: float = 0.4,
        settle_sec: float = 0.1,
        min_lateral_speed: float = 0.26,
        max_lateral_speed: float = 0.32,
        min_angular_speed: float = 0.38,
        max_angular_speed: float = 0.50,
    ) -> bool:
        """
        仅对齐横向误差和偏航角。

        适合 E 区这种 y 坐标和朝向基本固定、只需要把车摆正到一条扫描线上
        的场景。x 方向误差由后续的 x-only 调整接口处理。
        """
        if self._workspace_local_mode:
            self.node.get_logger().warn(
                '当前处于工作区局部控制模式，fine_align_yaw_and_lateral_to_pose 将临时退出该模式。'
            )
            self.exit_workspace_local_mode()

        target_pose = self._pose_to_target_tuple(target)
        self.node.get_logger().info(
            '开始横向+偏航对齐: '
            f'target=({target_pose[0]:.3f}, {target_pose[1]:.3f}, {target_pose[2]:.3f}), '
            f'y_tol={y_tol:.3f}, yaw_tol={yaw_tol:.3f}, '
            f'max_attempts={max_attempts}'
        )

        phase_attempts = max(1, int(max_attempts))

        for attempt in range(1, phase_attempts + 1):
            try:
                dx, dy, dyaw = self.get_pose_error(target_pose)
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().warn(
                    f'获取位姿误差失败，等待重试: {exc}'
                )
                time.sleep(settle_sec)
                continue

            self.node.get_logger().info(
                f'yaw phase attempt {attempt}: dx={dx:.3f}, dy={dy:.3f}, dyaw={dyaw:.3f}'
            )
            if abs(dyaw) < yaw_tol:
                self.node.get_logger().info('yaw phase reached tolerance')
                break

            angular_z = 0.7 * math.copysign(1.0, dyaw)
            angular_z = max(min(angular_z, max_angular_speed), -max_angular_speed)
            if 0.0 < abs(angular_z) < min_angular_speed:
                angular_z = min_angular_speed * math.copysign(1.0, angular_z)
            self.node.get_logger().info(
                f'executing yaw adjustment: angular_z={angular_z:.3f}, step_time={step_time_sec:.2f}s'
            )
            self.rotate_in_place(angular_z, duration_sec=step_time_sec)
            time.sleep(settle_sec)
        else:
            self._stop_car()
            return False

        for attempt in range(1, phase_attempts + 1):
            try:
                dx, dy, dyaw = self.get_pose_error(target_pose)
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().warn(
                    f'获取位姿误差失败，等待重试: {exc}'
                )
                time.sleep(settle_sec)
                continue

            self.node.get_logger().info(
                f'lateral phase attempt {attempt}: dx={dx:.3f}, dy={dy:.3f}, dyaw={dyaw:.3f}'
            )
            if abs(dy) < y_tol:
                self.node.get_logger().info('lateral phase reached tolerance')
                break

            vy = 0.6 * dy
            vy = max(min(vy, max_lateral_speed), -max_lateral_speed)
            if 0.0 < abs(vy) < min_lateral_speed:
                vy = min_lateral_speed * math.copysign(1.0, vy)

            self.node.get_logger().info(
                f'executing lateral adjustment: vy={vy:.3f}, step_time={step_time_sec:.2f}s'
            )

            self.move_relative(
                0.0,
                vy * step_time_sec,
                duration_sec=step_time_sec,
                max_speed=max_lateral_speed,
            )
            time.sleep(settle_sec)
        else:
            self._stop_car()
            return False

        for attempt in range(1, phase_attempts + 1):
            try:
                dx, dy, dyaw = self.get_pose_error(target_pose)
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().warn(
                    f'获取位姿误差失败，等待重试: {exc}'
                )
                time.sleep(settle_sec)
                continue

            self.node.get_logger().info(
                f'final yaw phase attempt {attempt}: dx={dx:.3f}, dy={dy:.3f}, dyaw={dyaw:.3f}'
            )
            if abs(dyaw) < yaw_tol:
                self.node.get_logger().info('final yaw phase reached tolerance')
                self._stop_car()
                return True

            angular_z = 0.7 * math.copysign(1.0, dyaw)
            angular_z = max(min(angular_z, max_angular_speed), -max_angular_speed)
            if 0.0 < abs(angular_z) < min_angular_speed:
                angular_z = min_angular_speed * math.copysign(1.0, angular_z)
            self.node.get_logger().info(
                f'executing final yaw adjustment: angular_z={angular_z:.3f}, step_time={step_time_sec:.2f}s'
            )
            self.rotate_in_place(angular_z, duration_sec=step_time_sec)
            time.sleep(settle_sec)

        self._stop_car()
        return False

    def fine_align_yaw_and_lateral_to_point(
        self,
        point_name: str,
        **kwargs,
    ) -> bool:
        """按点位名做横向+偏航对齐。"""
        return self.fine_align_yaw_and_lateral_to_pose(
            self.get_point_pose(point_name),
            **kwargs,
        )

    def fine_align_yaw_only_to_pose(
        self,
        target: str | tuple[float, float, float],
        yaw_tol: float = 0.12,
        max_attempts: int = 3,
        step_time_sec: float = 0.25,
        settle_sec: float = 0.05,
        min_angular_speed: float = 0.18,
        max_angular_speed: float = 0.28,
    ) -> bool:
        """只修正偏航角，不做横向位移。"""
        was_workspace_local_mode = self._workspace_local_mode
        if was_workspace_local_mode:
            self.exit_workspace_local_mode()

        target_pose = self._pose_to_target_tuple(target)
        self.node.get_logger().info(
            '开始仅偏航对齐: '
            f'target=({target_pose[0]:.3f}, {target_pose[1]:.3f}, {target_pose[2]:.3f}), '
            f'yaw_tol={yaw_tol:.3f}, max_attempts={max_attempts}'
        )

        try:
            for attempt in range(1, max(1, int(max_attempts)) + 1):
                try:
                    dx, dy, dyaw = self.get_pose_error(target_pose)
                except Exception as exc:  # noqa: BLE001
                    self.node.get_logger().warn(
                        f'获取位姿误差失败，等待重试: {exc}'
                    )
                    time.sleep(settle_sec)
                    continue

                self.node.get_logger().info(
                    f'yaw_only attempt {attempt}: dx={dx:.3f}, dy={dy:.3f}, dyaw={dyaw:.3f}'
                )
                if abs(dyaw) < yaw_tol:
                    self.node.get_logger().info('yaw-only phase reached tolerance')
                    self._stop_car()
                    return True

                angular_z = 0.7 * math.copysign(1.0, dyaw)
                angular_z = max(min(angular_z, max_angular_speed), -max_angular_speed)
                if 0.0 < abs(angular_z) < min_angular_speed:
                    angular_z = min_angular_speed * math.copysign(1.0, angular_z)
                self.node.get_logger().info(
                    f'executing yaw-only adjustment: angular_z={angular_z:.3f}, '
                    f'step_time={step_time_sec:.2f}s'
                )
                self.rotate_in_place(angular_z, duration_sec=step_time_sec)
                time.sleep(settle_sec)

            self._stop_car()
            return False
        finally:
            if was_workspace_local_mode:
                self.enter_workspace_local_mode()

    def fine_align_yaw_only_to_point(
        self,
        point_name: str,
        **kwargs,
    ) -> bool:
        """按点位名只做偏航对齐。"""
        return self.fine_align_yaw_only_to_pose(self.get_point_pose(point_name), **kwargs)

    def local_adjust_to_pose(
        self,
        target: str | tuple[float, float, float],
        xy_tol: float = 0.08,
        max_attempts: int = 8,
        step_time_sec: float = 0.4,
        settle_sec: float = 0.1,
        min_linear_speed_x: float = 0.26,
        min_linear_speed_y: float = 0.28,
        max_linear_speed: float = 0.32,
    ) -> bool:
        """
        工作区局部平移调整。

        仅允许前后/左右移动，不允许旋转。建议在完成粗精调后使用。
        """
        target_pose = self._pose_to_target_tuple(target)
        self.node.get_logger().info(
            '开始工作区局部平移调整: '
            f'target=({target_pose[0]:.3f}, {target_pose[1]:.3f}, {target_pose[2]:.3f}), '
            f'xy_tol={xy_tol:.3f}, max_attempts={max_attempts}, '
            f'min_linear_speed_x={min_linear_speed_x:.3f}, '
            f'min_linear_speed_y={min_linear_speed_y:.3f}, '
            f'max_linear_speed={max_linear_speed:.3f}'
        )

        self.enter_workspace_local_mode()

        for attempt in range(1, max(1, int(max_attempts)) + 1):
            try:
                dx, dy, _ = self.get_pose_error(target_pose)
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().warn(
                    f'获取位姿误差失败，等待重试: {exc}'
                )
                time.sleep(settle_sec)
                continue

            self.node.get_logger().info(
                f'local_adjust attempt {attempt}: dx={dx:.3f}, dy={dy:.3f}'
            )

            if abs(dx) < xy_tol and abs(dy) < xy_tol:
                self._stop_car()
                return True

            vx = max(min(0.6 * dx, max_linear_speed), -max_linear_speed)
            vy = max(min(0.6 * dy, max_linear_speed), -max_linear_speed)

            if 0.0 < abs(vx) < min_linear_speed_x:
                vx = min_linear_speed_x * math.copysign(1.0, vx)
            if 0.0 < abs(vy) < min_linear_speed_y:
                vy = min_linear_speed_y * math.copysign(1.0, vy)

            self.move_xy_only(
                vx * step_time_sec,
                vy * step_time_sec,
                duration_sec=step_time_sec,
                max_speed=max_linear_speed,
            )
            time.sleep(settle_sec)

        self._stop_car()
        return False

    def local_adjust_to_point(
        self,
        point_name: str,
        **kwargs,
    ) -> bool:
        """按点位名进行工作区局部平移调整。"""
        return self.local_adjust_to_pose(self.get_point_pose(point_name), **kwargs)

    def local_adjust_x_to_pose(
        self,
        target: str | tuple[float, float, float],
        x_tol: float = 0.08,
        max_attempts: int = 6,
        step_time_sec: float = 0.4,
        settle_sec: float = 0.1,
        min_linear_speed: float = 0.26,
        max_linear_speed: float = 0.32,
    ) -> bool:
        """
        仅沿 x 方向进行局部调整。

        适合 E1 / E2 / E3 / E4 这种 y 和 yaw 已经基本固定，只需要沿扫描线
        前后移动的场景。
        """
        target_pose = self._pose_to_target_tuple(target)
        self.node.get_logger().info(
            '开始 x 方向局部调整: '
            f'target=({target_pose[0]:.3f}, {target_pose[1]:.3f}, {target_pose[2]:.3f}), '
            f'x_tol={x_tol:.3f}, max_attempts={max_attempts}'
        )

        self.enter_workspace_local_mode()

        for attempt in range(1, max(1, int(max_attempts)) + 1):
            try:
                dx, dy, dyaw = self.get_pose_error(target_pose)
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().warn(
                    f'获取位姿误差失败，等待重试: {exc}'
                )
                time.sleep(settle_sec)
                continue

            self.node.get_logger().info(
                f'x_only attempt {attempt}: dx={dx:.3f}, dy={dy:.3f}, dyaw={dyaw:.3f}'
            )

            if abs(dx) < x_tol:
                self._stop_car()
                return True

            vx = 0.6 * dx
            vx = max(min(vx, max_linear_speed), -max_linear_speed)
            if 0.0 < abs(vx) < min_linear_speed:
                vx = min_linear_speed * math.copysign(1.0, vx)

            self.move_relative(
                vx * step_time_sec,
                0.0,
                duration_sec=step_time_sec,
                max_speed=max_linear_speed,
            )
            time.sleep(settle_sec)

        self._stop_car()
        return False

    def local_adjust_x_to_point(
        self,
        point_name: str,
        **kwargs,
    ) -> bool:
        """按点位名进行 x 方向局部调整。"""
        return self.local_adjust_x_to_pose(self.get_point_pose(point_name), **kwargs)

    def local_adjust_y_to_pose(
        self,
        target: str | tuple[float, float, float],
        y_tol: float = 0.08,
        max_attempts: int = 6,
        step_time_sec: float = 0.4,
        settle_sec: float = 0.1,
        min_linear_speed: float = 0.26,
        max_linear_speed: float = 0.32,
    ) -> bool:
        """
        仅沿 y 方向进行局部调整。

        适合 E 区这种前后方向已经基本对齐，只需要把横向位置压准的场景。
        """
        target_pose = self._pose_to_target_tuple(target)
        self.node.get_logger().info(
            '开始 y 方向局部调整: '
            f'target=({target_pose[0]:.3f}, {target_pose[1]:.3f}, {target_pose[2]:.3f}), '
            f'y_tol={y_tol:.3f}, max_attempts={max_attempts}'
        )

        self.enter_workspace_local_mode()

        for attempt in range(1, max(1, int(max_attempts)) + 1):
            try:
                dx, dy, dyaw = self.get_pose_error(target_pose)
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().warn(
                    f'获取位姿误差失败，等待重试: {exc}'
                )
                time.sleep(settle_sec)
                continue

            self.node.get_logger().info(
                f'y_only attempt {attempt}: dx={dx:.3f}, dy={dy:.3f}, dyaw={dyaw:.3f}'
            )

            if abs(dy) < y_tol:
                self._stop_car()
                return True

            vy = 0.6 * dy
            vy = max(min(vy, max_linear_speed), -max_linear_speed)
            if 0.0 < abs(vy) < min_linear_speed:
                vy = min_linear_speed * math.copysign(1.0, vy)

            self.move_relative(
                0.0,
                vy * step_time_sec,
                duration_sec=step_time_sec,
                max_speed=max_linear_speed,
            )
            time.sleep(settle_sec)

        self._stop_car()
        return False

    def local_adjust_y_to_point(
        self,
        point_name: str,
        **kwargs,
    ) -> bool:
        """按点位名进行 y 方向局部调整。"""
        return self.local_adjust_y_to_pose(self.get_point_pose(point_name), **kwargs)



def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Run Nav2 to a waypoint or a named point.',
        allow_abbrev=False,
    )
    parser.add_argument(
        '--waypoint-file',
        default=_default_waypoint_file(),
        help='YAML file that contains main_points/qr_points/grasp_points',
    )
    parser.add_argument(
        '--point-name',
        help='Named point in waypoints.yaml. If set, use this instead of x/y/yaw.',
    )
    parser.add_argument(
        '--x',
        type=float,
        help='Target x in map frame. If set, x/y/yaw must all be provided.',
    )
    parser.add_argument(
        '--y',
        type=float,
        help='Target y in map frame. If set, x/y/yaw must all be provided.',
    )
    parser.add_argument(
        '--yaw',
        type=float,
        help='Target yaw in radians. If set, x/y/yaw must all be provided.',
    )
    parser.add_argument(
        '--timeout-sec',
        type=float,
        default=120.0,
        help='Maximum time to wait for Nav2 to finish the goal',
    )
    parser.add_argument(
        '--nav2-wait-timeout-sec',
        type=float,
        default=60.0,
        help='Maximum time to wait for Nav2 to become active before aborting',
    )
    parser.add_argument(
        '--fine-align',
        action='store_true',
        help='Run a short fine alignment after reaching the goal',
    )
    return parser


class NavTaskRunner(Node):
    def __init__(self, waypoint_file: str, nav2_wait_timeout_sec: float) -> None:
        super().__init__('mission_nav_task_runner')
        self.nav_task = NavTask(self, waypoint_file=waypoint_file)
        self.nav2_wait_timeout_sec = nav2_wait_timeout_sec

    def run_named_point(self, point_name: str, timeout_sec: float, fine_align: bool) -> bool:
        ok = self.nav_task.nav_to_point(
            point_name,
            timeout_sec=timeout_sec,
            wait_nav2_timeout_sec=self.nav2_wait_timeout_sec,
        )
        if ok and fine_align:
            self.nav_task.fine_align_to_point(point_name)
        return ok

    def run_pose(self, x: float, y: float, yaw: float, timeout_sec: float, fine_align: bool) -> bool:
        self.nav_task.wait_for_nav2(timeout_sec=self.nav2_wait_timeout_sec)
        ok = self.nav_task.go_to_pose(x, y, yaw, timeout_sec=timeout_sec)
        if ok and fine_align:
            self.nav_task.fine_align_to_pose((x, y, yaw))
        return ok


def main(argv: list[str] | None = None) -> int:
    args, _ = _build_parser().parse_known_args(argv)

    rclpy.init(args=[])
    node = NavTaskRunner(
        waypoint_file=args.waypoint_file,
        nav2_wait_timeout_sec=args.nav2_wait_timeout_sec,
    )

    try:
        if args.point_name:
            ok = node.run_named_point(
                args.point_name,
                timeout_sec=args.timeout_sec,
                fine_align=args.fine_align,
            )
            return 0 if ok else 1

        if any(value is not None for value in (args.x, args.y, args.yaw)):
            if not all(value is not None for value in (args.x, args.y, args.yaw)):
                print('x/y/yaw must be provided together', flush=True)
                return 2
            ok = node.run_pose(
                float(args.x),
                float(args.y),
                float(args.yaw),
                timeout_sec=args.timeout_sec,
                fine_align=args.fine_align,
            )
            return 0 if ok else 1

        print('either --point-name or --x/--y/--yaw must be provided', flush=True)
        return 2
    except TimeoutError as exc:
        print(str(exc), flush=True)
        return 1
    except (FileNotFoundError, IndexError, KeyError, ValueError, TypeError) as exc:
        print(str(exc), flush=True)
        return 2
    finally:
        node.nav_task.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
