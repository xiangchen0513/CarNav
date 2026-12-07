from __future__ import annotations

import argparse
import os
import threading
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String

from msg_interfaces.srv import ControlGripper, MoveToPose


def _default_arm_pose_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'arm_pose.yaml',
    )


def _load_arm_poses(
    arm_pose_file: str,
) -> dict[str, tuple[float, float, float, float, float, float]]:
    pose_path = Path(arm_pose_file).expanduser()
    if not pose_path.is_file():
        raise FileNotFoundError(f'arm pose file not found: {pose_path}')

    with pose_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    raw_poses = data.get('arm_poses', {})
    if not isinstance(raw_poses, dict):
        raise ValueError(f'invalid arm_poses format in {pose_path}: expected a mapping')

    poses: dict[str, tuple[float, float, float, float, float, float]] = {}
    for name, pose in raw_poses.items():
        if not isinstance(pose, (list, tuple)) or len(pose) != 6:
            raise ValueError(f'invalid arm pose format for {name} in {pose_path}: {pose}')
        poses[str(name)] = (
            float(pose[0]),
            float(pose[1]),
            float(pose[2]),
            float(pose[3]),
            float(pose[4]),
            float(pose[5]),
        )

    if not poses:
        raise ValueError(f'no arm poses found in {pose_path}')

    return poses


class Xarm6(Node):
    """机械臂执行层。

    公开接口只保留：
    - 命名位姿移动
    - 显式位姿移动
    - 夹爪控制
    """

    def __init__(
        self,
        arm_pose_file: str | None = None,
    ) -> None:
        super().__init__('xarm6')

        self.arm_pose_file = arm_pose_file or _default_arm_pose_file()
        self.arm_poses = _load_arm_poses(self.arm_pose_file)

        self.arm_pose_client_ = self.create_client(MoveToPose, '/arm_goal_pose')
        self.arm_gripper_client_ = self.create_client(ControlGripper, '/gripper_control')
        self.task_state_pub_ = self.create_publisher(String, '/arm_task_state', 10)

        # 兼容旧的字符串触发入口，后续可由上层逐步替换为直接方法调用。
        self.trigger_sub_ = self.create_subscription(
            String,
            '/arm_trigger',
            self.on_trigger_received,
            10,
        )

        self.get_logger().info('Xarm6 ready')

    @staticmethod
    def _normalize_pose_name(pose_name: str) -> str:
        value = pose_name.strip()
        alias_map = {
            'left': 'observe_d',
            'left_view': 'observe_d',
            'right': 'observe_d',
            'right_view': 'observe_d',
            'observe': 'observe_d',
            'left_place': 'place_e',
            'right_place': 'place_e',
            'place': 'place_e',
            'grasp_hold': 'place_d',
        }
        return alias_map.get(value, value)

    def _publish_task_state(self, state: str, pose_name: str | None = None) -> None:
        msg = String()
        msg.data = f'{state}@{pose_name}' if pose_name else state
        self.task_state_pub_.publish(msg)
        self.get_logger().info(f'Published arm task state: {msg.data}')

    def _require_named_pose(self, pose_name: str) -> tuple[float, float, float, float, float, float]:
        normalized_pose_name = self._normalize_pose_name(pose_name)
        pose = self.arm_poses.get(normalized_pose_name)
        if pose is None:
            raise KeyError(f'arm pose not found: {pose_name}')
        return pose

    def _wait_for_move_result(self, future, timeout_sec: float) -> bool:
        done = threading.Event()
        result_box: list[bool] = [False]
        error_box: list[BaseException] = []

        def _on_done(fut) -> None:
            try:
                response = fut.result()
                result_box[0] = bool(response.success)
                if not response.success:
                    self.get_logger().error(
                        f'Arm move failed, variance={response.variance:.3f}'
                    )
            except BaseException as exc:  # noqa: BLE001
                error_box.append(exc)
            finally:
                done.set()

        future.add_done_callback(_on_done)
        if not done.wait(timeout_sec):
            self.get_logger().error(
                f'Arm move timed out after {timeout_sec:.1f} seconds'
            )
            return False
        if error_box:
            self.get_logger().error(f'Arm move request failed: {error_box[0]}')
            return False
        return result_box[0]

    def _wait_for_gripper_result(self, future, timeout_sec: float) -> bool:
        done = threading.Event()
        result_box: list[bool] = [False]
        error_box: list[BaseException] = []

        def _on_done(fut) -> None:
            try:
                response = fut.result()
                result_box[0] = bool(response.success)
                if not response.success:
                    self.get_logger().error(
                        'Gripper control failed, '
                        f'actual distance={response.actual_distance:.1f} mm'
                    )
            except BaseException as exc:  # noqa: BLE001
                error_box.append(exc)
            finally:
                done.set()

        future.add_done_callback(_on_done)
        if not done.wait(timeout_sec):
            self.get_logger().error(
                f'Gripper command timed out after {timeout_sec:.1f} seconds'
            )
            return False
        if error_box:
            self.get_logger().error(f'Gripper request failed: {error_box[0]}')
            return False
        return result_box[0]

    def move_arm_to_target(self, pose_name: str, timeout_sec: float = 60.0) -> bool:
        """按命名位姿移动机械臂。"""
        pose = self._require_named_pose(pose_name)
        self.get_logger().info(
            f'Moving arm to named pose: {self._normalize_pose_name(pose_name)}'
        )
        return self.move_arm_to_pose(*pose, timeout_sec=timeout_sec)

    def move_arm_to_pose(
        self,
        x: float,
        y: float,
        z: float,
        rx: float,
        ry: float,
        rz: float,
        timeout_sec: float = 60.0,
    ) -> bool:
        """按显式 6D 位姿移动机械臂。"""
        request = MoveToPose.Request()
        request.x = float(x)
        request.y = float(y)
        request.z = float(z)
        request.rx = float(rx)
        request.ry = float(ry)
        request.rz = float(rz)

        if not self.arm_pose_client_.wait_for_service(timeout_sec=3.0):
            self.get_logger().error('/arm_goal_pose service unavailable')
            return False

        self.get_logger().info(
            'Send arm target pose: '
            f'x={request.x:.3f}, y={request.y:.3f}, z={request.z:.3f}, '
            f'rx={request.rx:.3f}, ry={request.ry:.3f}, rz={request.rz:.3f}'
        )
        future = self.arm_pose_client_.call_async(request)
        return self._wait_for_move_result(future, timeout_sec=timeout_sec)

    def set_gripper(self, distance: float, timeout_sec: float = 3.0) -> bool:
        """按夹爪目标开度控制夹爪。"""
        if not self.arm_gripper_client_.wait_for_service(timeout_sec=3.0):
            self.get_logger().error('/gripper_control service unavailable')
            return False

        request = ControlGripper.Request()
        request.target_distance = float(distance)
        self.get_logger().info(f'Send gripper command: {request.target_distance:.1f} mm')
        future = self.arm_gripper_client_.call_async(request)
        return self._wait_for_gripper_result(future, timeout_sec=timeout_sec)

    def open_gripper(self, timeout_sec: float = 3.0) -> bool:
        """打开夹爪。"""
        return self.set_gripper(850.0, timeout_sec=timeout_sec)

    def prepare_gripper(self, timeout_sec: float = 3.0) -> bool:
        """识别前将夹爪调整到准备开度。"""
        return self.set_gripper(650.0, timeout_sec=timeout_sec)

    def close_gripper(self, timeout_sec: float = 8.0) -> bool:
        """闭合夹爪。"""
        return self.set_gripper(450.0, timeout_sec=timeout_sec)

    def _run_trigger_command(self, raw: str) -> None:
        parts = raw.strip().split('@')
        command = parts[0]

        if command == 'arm_pose':
            if len(parts) == 2:
                pose_name = self._normalize_pose_name(parts[1])
                if self.move_arm_to_target(pose_name):
                    self.get_logger().info(f'Named pose completed: {pose_name}')
                    self._publish_task_state('move_named_pose_done', pose_name)
            elif len(parts) == 7:
                try:
                    x, y, z, rx, ry, rz = map(float, parts[1:])
                except ValueError:
                    self.get_logger().error('arm_pose parse failed, expected float values')
                    return
                self.move_arm_to_pose(x, y, z, rx, ry, rz)
            else:
                self.get_logger().warn('arm_pose argument count mismatch')
        elif command == 'gripper_distance':
            if len(parts) != 2:
                self.get_logger().warn('gripper_distance argument count mismatch')
                return
            try:
                distance = float(parts[1])
            except ValueError:
                self.get_logger().error('gripper_distance parse failed, expected float')
                return
            self.set_gripper(distance)
        else:
            self.get_logger().warn(f'Unknown trigger command: {command}')

    def on_trigger_received(self, msg: String) -> None:
        """兼容旧的字符串触发入口。"""
        raw = msg.data
        self.get_logger().info(f'Received arm trigger: {raw}')
        threading.Thread(
            target=self._run_trigger_command,
            args=(raw,),
            daemon=True,
        ).start()


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Run the xarm6 control node.',
        allow_abbrev=False,
    )
    parser.add_argument('--arm-pose-file', default=_default_arm_pose_file())
    return parser


def main(argv: list[str] | None = None) -> int:
    args, _ = _build_parser().parse_known_args(argv)

    rclpy.init(args=[])
    node = Xarm6(
        arm_pose_file=args.arm_pose_file,
    )

    try:
        rclpy.spin(node)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
