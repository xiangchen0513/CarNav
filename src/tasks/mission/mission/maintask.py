from __future__ import annotations

"""比赛主程序总入口。

主流程分成五个阶段：
- TaskStage1: A / B / C / C2 / E 区粗导航
- TaskStage2: 到工作区后的横向 + 偏航校准，不再交给 Nav2
- TaskStage3: E 区四点扫码建表，期间只做 x 方向微调，生成 `qr_slot_map_runtime.yaml` 并把映射注入放置流程
- TaskStage4: D1 / D2 / D3 / D4 抓放循环，放置位由视觉结果决定
- TaskStage5: 最后导航到 F 区收尾
"""

import argparse
import os
import time
import threading
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from .apps.arm_manager import Xarm6
from .grasp_task import GraspTask
from .nav_task import NavTask
from .scan_task import ScanResult, ScanTask
from .place_task import PlaceTask


def _default_waypoint_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'waypoints.yaml',
    )


def _default_aruco_item_map_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'aruco_item_map.yaml',
    )


def _default_qr_slot_map_runtime_file() -> str:
    return os.path.join(
        get_package_share_directory('mission'),
        'config',
        'qr_slot_map_runtime.yaml',
    )


def _load_marker_to_class_map(aruco_item_map_file: str) -> dict[int, str]:
    map_path = Path(aruco_item_map_file).expanduser()
    if not map_path.is_file():
        raise FileNotFoundError(f'aruco item map file not found: {map_path}')

    with map_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    raw_mapping = data.get('marker_to_class', {})
    if not isinstance(raw_mapping, dict):
        raise ValueError(
            f'invalid marker_to_class format in {map_path}: expected a mapping'
        )

    marker_to_class: dict[int, str] = {}
    for marker_id, class_name in raw_mapping.items():
        try:
            marker_key = int(marker_id)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f'invalid marker id in {map_path}: {marker_id}'
            ) from exc
        marker_to_class[marker_key] = str(class_name)

    if not marker_to_class:
        raise ValueError(f'no marker_to_class entries found in {map_path}')

    return marker_to_class


def _parse_marker_id_from_qr_text(qr_text: str) -> int:
    text = str(qr_text).strip()
    if not text.startswith('aruco_'):
        raise ValueError(f'invalid qr text, expected aruco_<id>: {text}')

    try:
        return int(text.split('_', 1)[1])
    except (IndexError, ValueError) as exc:
        raise ValueError(f'invalid qr text, expected aruco_<id>: {text}') from exc


class Maintask(Node):
    """比赛主流程编排节点。"""

    grasp_cycle_points: tuple[str, ...] = ('D1', 'D2', 'D3', 'D4')
    fixed_slot_to_class_map: dict[str, str] = {
        'E1': 'drink',
        'E2': 'meat',
        'E3': 'fruit',
        'E4': 'vegetable',
    }

    def __init__(
        self,
        waypoint_file: str | None = None,
        aruco_item_map_file: str | None = None,
        qr_slot_map_runtime_file: str | None = None,
        arm_pose_file: str | None = None,
        camera_config_file: str | None = None,
        nav2_wait_timeout_sec: float = 60.0,
        nav_timeout_sec: float = 120.0,
        stage4_retry_count: int = 2,
        stage4_retry_delay_sec: float = 1.0,
        use_dynamic_e_mapping: bool = False,
    ) -> None:
        super().__init__('maintask')

        self.waypoint_file = waypoint_file or _default_waypoint_file()
        self.aruco_item_map_file = aruco_item_map_file or _default_aruco_item_map_file()
        self.qr_slot_map_runtime_file = (
            qr_slot_map_runtime_file or _default_qr_slot_map_runtime_file()
        )
        self.arm_pose_file = arm_pose_file or os.path.join(
            get_package_share_directory('mission'),
            'config',
            'arm_pose.yaml',
        )
        self.camera_config_file = camera_config_file or os.path.join(
            get_package_share_directory('mission'),
            'config',
            'camera_config.yaml',
        )
        self.nav2_wait_timeout_sec = float(nav2_wait_timeout_sec)
        self.nav_timeout_sec = float(nav_timeout_sec)
        self.stage4_retry_count = max(1, int(stage4_retry_count))
        self.stage4_retry_delay_sec = float(stage4_retry_delay_sec)
        self.use_dynamic_e_mapping = bool(use_dynamic_e_mapping)
        self.marker_to_class_map = _load_marker_to_class_map(self.aruco_item_map_file)
        self.scan_task: ScanTask | None = None
        self.scan_result: ScanResult | None = None

        self.xarm = Xarm6(arm_pose_file=self.arm_pose_file)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._spin_thread = threading.Thread(
            target=self._executor.spin,
            daemon=True,
        )

        self._xarm_executor = SingleThreadedExecutor()
        self._xarm_executor.add_node(self.xarm)
        self._xarm_spin_thread = threading.Thread(
            target=self._xarm_executor.spin,
            daemon=True,
        )

        self._spin_thread.start()
        self._xarm_spin_thread.start()

        self.nav_task = NavTask(
            self,
            waypoint_file=self.waypoint_file,
        )
        self.scan_task = ScanTask(
            camera_config_file=self.camera_config_file,
        )
        self.grasp_task = GraspTask(
            camera_config_file=self.camera_config_file,
            arm_pose_file=self.arm_pose_file,
            xarm=self.xarm,
        )
        self.place_task = PlaceTask(
            xarm=self.xarm,
            arm_pose_file=self.arm_pose_file,
            camera_config_file=self.camera_config_file,
        )

    def close(self) -> None:
        """释放子任务和共享机械臂资源。"""
        try:
            if hasattr(self, '_executor') and self._executor is not None:
                self._executor.shutdown()
            if hasattr(self, '_spin_thread') and self._spin_thread is not None:
                self._spin_thread.join(timeout=1.0)
            if hasattr(self, '_xarm_executor') and self._xarm_executor is not None:
                self._xarm_executor.shutdown()
            if hasattr(self, '_xarm_spin_thread') and self._xarm_spin_thread is not None:
                self._xarm_spin_thread.join(timeout=1.0)
            if hasattr(self, 'scan_task') and self.scan_task is not None:
                self.scan_task.close()
                self.scan_task.destroy_node()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Failed to close scan_task: {exc}')

        try:
            if hasattr(self, 'grasp_task') and self.grasp_task is not None:
                self.grasp_task.close()
                self.grasp_task.destroy_node()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Failed to close grasp_task: {exc}')

        try:
            if hasattr(self, 'place_task') and self.place_task is not None:
                self.place_task.close()
                self.place_task.destroy_node()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Failed to destroy place_task: {exc}')

        try:
            if hasattr(self, 'xarm') and self.xarm is not None:
                self.xarm.destroy_node()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Failed to destroy shared xarm node: {exc}')

    def _return_arm_home_best_effort(self, reason: str) -> None:
        """识别失败时尽量把机械臂收回 home 位姿。"""
        try:
            self.get_logger().warn(f'{reason}，尝试将机械臂回到 home 位姿')
            if not self.xarm.move_arm_to_target('home'):
                self.get_logger().warn('failed to move arm back to home')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'failed to move arm back to home: {exc}')

    def _navigate_point(self, point_name: str, wait_nav2: bool = True) -> bool:
        self.get_logger().info(f'准备导航到点位: {point_name}')
        ok = self.nav_task.nav_to_point(
            point_name,
            timeout_sec=self.nav_timeout_sec,
            wait_nav2_timeout_sec=self.nav2_wait_timeout_sec,
            wait_nav2=wait_nav2,
        )
        if not ok:
            raise RuntimeError(f'navigation to {point_name} failed')
        self.get_logger().info(f'已到达点位: {point_name}')
        return True

    def _navigate_points(self, point_names: list[str]) -> None:
        if not point_names:
            return

        self.get_logger().info('TaskStage1 开始前等待 Nav2 就绪。')
        self.nav_task.wait_for_nav2(timeout_sec=self.nav2_wait_timeout_sec)
        for point_name in point_names:
            self._navigate_point(point_name, wait_nav2=False)

    def TaskStage1(self) -> None:
        """第一阶段：依次导航到 A、B、C、C2、E 区。"""
        self.get_logger().info('TaskStage1 开始：A / B / C / C2 / E 区粗导航。')
        self._navigate_points(['A', 'B', 'C', 'C2', 'E'])
        self.get_logger().info('TaskStage1 完成。')

    def TaskStage2(self) -> None:
        """第二阶段：到工作区后的横向 + 偏航校准。"""
        self.get_logger().info('TaskStage2 开始：重点对齐 y 坐标和偏航角，不调用 Nav2。')
        self.get_logger().info('TaskStage2 目标点位: E')
        if not self.nav_task.fine_align_yaw_and_lateral_to_point('E', max_attempts=8):
            raise RuntimeError('TaskStage2 yaw/lateral alignment failed at point E')

        self.get_logger().info('TaskStage2 末尾执行一次航向角收尾校准。')
        for attempt in range(1, 7):
            try:
                _, _, dyaw = self.nav_task.get_pose_error('E')
            except Exception as exc:  # noqa: BLE001
                raise RuntimeError(f'TaskStage2 final yaw check failed: {exc}') from exc

            self.get_logger().info(
                f'TaskStage2 final yaw attempt {attempt}: dyaw={dyaw:.3f}'
            )
            if abs(dyaw) < 0.08:
                self.get_logger().info('TaskStage2 航向角收尾完成。')
                break

            angular_z = 0.45 if dyaw > 0.0 else -0.45
            self.nav_task.rotate_in_place(angular_z, duration_sec=0.25)
            time.sleep(0.08)
        else:
            raise RuntimeError('TaskStage2 final yaw correction failed')

        self.get_logger().info('TaskStage2 完成。')

    def _inject_scan_mapping(self, scan_result: ScanResult) -> None:
        """将扫码结果注入放置流程。"""
        self.place_task.update_slot_map(scan_result.class_to_slot)
        self.get_logger().info(
            '已将扫码映射注入放置流程: '
            f'{scan_result.class_to_slot}'
        )

    def _build_qr_slot_runtime_map(
        self,
        slot_to_aruco: dict[str, str],
    ) -> tuple[dict[str, str], dict[str, str]]:
        """把 E 区槽位到 ArUco 的映射转换成最终的槽位到物品/物品到槽位映射。"""
        slot_to_class: dict[str, str] = {}
        class_to_slot: dict[str, str] = {}

        for slot_name, qr_text in slot_to_aruco.items():
            marker_id = _parse_marker_id_from_qr_text(qr_text)
            item_class = self.marker_to_class_map.get(marker_id)
            if item_class is None:
                raise KeyError(f'no class mapping found for marker id: {marker_id}')
            slot_to_class[str(slot_name)] = str(item_class)
            class_to_slot[str(item_class)] = str(slot_name)

        return slot_to_class, class_to_slot

    def _build_fixed_qr_slot_runtime_map(self) -> tuple[dict[str, str], dict[str, str]]:
        """返回比赛当天固定使用的槽位到物品/物品到槽位映射。"""
        slot_to_class = dict(self.fixed_slot_to_class_map)
        class_to_slot = {item_class: slot_name for slot_name, item_class in slot_to_class.items()}
        return slot_to_class, class_to_slot

    def _write_qr_slot_runtime_map(
        self,
        slot_to_aruco: dict[str, str],
        slot_to_class: dict[str, str],
        class_to_slot: dict[str, str],
    ) -> None:
        output_path = Path(self.qr_slot_map_runtime_file).expanduser()
        output_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            'slot_to_aruco': slot_to_aruco,
            'slot_to_class': slot_to_class,
            'class_to_slot': class_to_slot,
        }
        with output_path.open('w', encoding='utf-8') as f:
            yaml.safe_dump(payload, f, allow_unicode=True, sort_keys=False)
        self.get_logger().info(f'Saved runtime QR slot map to {output_path}')

    def _get_grasp_item_class(self, grasp_result) -> str:
        """从抓取结果中提取物品类别。"""
        detection = getattr(grasp_result, 'detection', None)
        if not isinstance(detection, dict):
            raise RuntimeError('grasp result missing detection data')

        item_class = detection.get('class_name') or detection.get('parsed_class')
        if not item_class:
            raise RuntimeError('grasp result missing class_name')
        return str(item_class)

    def _get_place_slot_for_item(self, item_class: str) -> str:
        """根据物品类别查找放置槽位。"""
        if self.scan_result is None:
            raise RuntimeError('scan_result is not available')

        slot_name = self.scan_result.class_to_slot.get(item_class)
        if not slot_name:
            raise KeyError(f'no E slot mapped for item class: {item_class}')
        return slot_name

    def _calibrate_stage4_point(
        self,
        point_name: str,
        point_role: str,
        axis_order: tuple[str, str] = ('x', 'y'),
    ) -> None:
        """在 D / E 点位前做单轴位置校准，再做偏航收尾。"""
        target_x, target_y, target_yaw = self.nav_task.get_point_pose(point_name)
        self.get_logger().info(
            f'TaskStage4 {point_role} 点位 {point_name}: '
            f'开始单轴校准 + 偏航收尾, '
            f'target=({target_x:.3f}, {target_y:.3f}, {target_yaw:.3f})'
        )

        for phase_name, axis in [
            ('粗校准阶段 1/2', axis_order[0]),
            ('粗校准阶段 2/2', axis_order[1]),
            ('细校准阶段 1/2', axis_order[0]),
            ('细校准阶段 2/2', axis_order[1]),
        ]:
            if axis == 'x':
                self.get_logger().info(
                    f'TaskStage4 {point_role} 点位 {point_name}: '
                    f'执行{phase_name}: x 方向调整 '
                    '(x_tol=0.06, max_attempts=16, step_time=0.35s)'
                    if '粗' in phase_name
                    else f'TaskStage4 {point_role} 点位 {point_name}: '
                    f'执行{phase_name}: x 方向收尾 '
                    '(x_tol=0.04, max_attempts=10, step_time=0.30s)'
                )
                ok = self.nav_task.local_adjust_x_to_point(
                    point_name,
                    x_tol=0.06 if '粗' in phase_name else 0.04,
                    max_attempts=16 if '粗' in phase_name else 10,
                    step_time_sec=0.35 if '粗' in phase_name else 0.30,
                    settle_sec=0.10,
                    min_linear_speed=0.26,
                    max_linear_speed=0.40 if '粗' in phase_name else 0.32,
                )
            else:
                self.get_logger().info(
                    f'TaskStage4 {point_role} 点位 {point_name}: '
                    f'执行{phase_name}: y 方向调整 '
                    '(y_tol=0.06, max_attempts=24, step_time=0.40s)'
                    if '粗' in phase_name
                    else f'TaskStage4 {point_role} 点位 {point_name}: '
                    f'执行{phase_name}: y 方向收尾 '
                    '(y_tol=0.04, max_attempts=14, step_time=0.35s)'
                )
                ok = self.nav_task.local_adjust_y_to_point(
                    point_name,
                    y_tol=0.06 if '粗' in phase_name else 0.04,
                    max_attempts=24 if '粗' in phase_name else 14,
                    step_time_sec=0.40 if '粗' in phase_name else 0.35,
                    settle_sec=0.10,
                    min_linear_speed=0.38 if '粗' in phase_name else 0.32,
                    max_linear_speed=0.48 if '粗' in phase_name else 0.45,
                )

            if not ok:
                raise RuntimeError(
                    f'failed {phase_name.lower()} {axis} calibration to {point_name}'
                )

            self.get_logger().info(
                f'TaskStage4 {point_role} 点位 {point_name}: '
                f'{axis} 方向{"粗" if "粗" in phase_name else "细"}校准完成'
            )

        self.get_logger().info(
            f'TaskStage4 {point_role} 点位 {point_name}: '
            '开始偏航收尾校正 '
            '(yaw_tol=0.12, max_attempts=5, step_time=0.30s)'
        )
        yaw_ok = self.nav_task.fine_align_yaw_only_to_point(
            point_name,
            yaw_tol=0.12,
            max_attempts=5,
            step_time_sec=0.30,
            settle_sec=0.05,
            min_angular_speed=0.18,
            max_angular_speed=0.28,
        )
        if not yaw_ok:
            raise RuntimeError(f'failed yaw correction to {point_name}')

        self.get_logger().info(
            f'TaskStage4 {point_role} 点位 {point_name}: 校准完成'
        )

    def _run_grasp_step(self, d_point: str) -> tuple[str, str]:
        """执行一次 D 区抓取，并返回物品类别和放置槽位。"""
        self.get_logger().info(f'TaskStage4 {d_point}: 开始抓取前校准')
        self._calibrate_stage4_point(d_point, '抓取', axis_order=('y', 'x'))

        self.get_logger().info(
            f'TaskStage4 {d_point}: 开始抓取识别与机械臂动作, '
            'observe_pose=observe_d, hold_pose=place_d'
        )
        grasp_result = self.grasp_task.run_grasp(
            observe_pose_name='observe_d',
            hold_pose_name='place_d',
        )
        if not grasp_result.success:
            if grasp_result.stage == 'detect':
                self._return_arm_home_best_effort(
                    f'{d_point} 抓取识别失败: {grasp_result.error_message}'
                )
            raise RuntimeError(
                f'grasp failed at {d_point}: {grasp_result.error_message}'
            )

        item_class = self._get_grasp_item_class(grasp_result)
        e_slot = self._get_place_slot_for_item(item_class)
        self.get_logger().info(
            f'{d_point} 抓到物体类别 {item_class}，对应放置槽位为 {e_slot}'
        )
        return item_class, e_slot

    def _run_place_step(self, d_point: str, item_class: str, e_slot: str) -> None:
        """执行一次 E 区放置。"""
        self.get_logger().info(
            f'TaskStage4 {d_point}: 开始放置前校准, '
            f'item={item_class}, target_slot={e_slot}'
        )
        self._calibrate_stage4_point(e_slot, '放置')

        self.get_logger().info(
            f'TaskStage4 {d_point}: 开始放置动作, '
            'observe_pose=observe_e, place_pose=place_e, use_vision_place=True'
        )
        place_result = self.place_task.run_place(
            target_slot_name=e_slot,
            item_name=item_class,
            observe_pose_name='observe_e',
            place_pose_name='place_e',
            use_vision_place=True,
        )
        if not place_result.success:
            if place_result.stage == 'detect':
                self._return_arm_home_best_effort(
                    f'{d_point} 放置识别失败: {place_result.error_message}'
                )
            raise RuntimeError(f'place failed at {e_slot}: {place_result.error_message}')
        self.get_logger().info(
            f'TaskStage4 {d_point}: 放置动作完成, '
            f'item={item_class}, target_slot={e_slot}'
        )

    def _run_pick_and_place_cycle(self, d_point: str) -> None:
        """执行一次 D -> E 的抓取放置循环。"""
        self.get_logger().info(f'开始子任务: 从 {d_point} 抓取并放置')

        item_class, e_slot = self._run_grasp_step(d_point)
        self._run_place_step(d_point, item_class, e_slot)

    def _run_pick_and_place_cycle_with_retry(self, d_point: str) -> None:
        """执行一次抓放循环，并在失败时分别重试抓取和放置。"""
        grasp_result: tuple[str, str] | None = None
        last_error: Exception | None = None

        for attempt in range(1, self.stage4_retry_count + 1):
            self.get_logger().info(
                f'TaskStage4 {d_point}: 抓取第 {attempt}/{self.stage4_retry_count} 次尝试开始'
            )
            try:
                grasp_result = self._run_grasp_step(d_point)
                self.get_logger().info(
                    f'TaskStage4 {d_point}: 抓取第 {attempt} 次尝试成功'
                )
                break
            except Exception as exc:  # noqa: BLE001
                last_error = exc
                self.get_logger().error(
                    f'TaskStage4 {d_point}: 抓取第 {attempt} 次尝试失败: {exc}'
                )
                if attempt < self.stage4_retry_count:
                    self.get_logger().info(
                        f'TaskStage4 {d_point}: '
                        f'等待 {self.stage4_retry_delay_sec:.1f} 秒后重试抓取'
                    )
                    time.sleep(self.stage4_retry_delay_sec)

        if grasp_result is None:
            raise RuntimeError(f'TaskStage4 {d_point} grasp failed after retries: {last_error}')

        item_class, e_slot = grasp_result
        last_error = None

        for attempt in range(1, self.stage4_retry_count + 1):
            self.get_logger().info(
                f'TaskStage4 {d_point}: 放置第 {attempt}/{self.stage4_retry_count} 次尝试开始'
            )
            try:
                self._run_place_step(d_point, item_class, e_slot)
                self.get_logger().info(
                    f'TaskStage4 {d_point}: 放置第 {attempt} 次尝试成功'
                )
                return
            except Exception as exc:  # noqa: BLE001
                last_error = exc
                self.get_logger().error(
                    f'TaskStage4 {d_point}: 放置第 {attempt} 次尝试失败: {exc}'
                )
                if attempt < self.stage4_retry_count:
                    self.get_logger().info(
                        f'TaskStage4 {d_point}: '
                        f'等待 {self.stage4_retry_delay_sec:.1f} 秒后重试放置'
                    )
                    time.sleep(self.stage4_retry_delay_sec)

        if last_error is not None:
            raise RuntimeError(f'TaskStage4 {d_point} place failed after retries: {last_error}')

    def _run_stage4_exit_maneuver(self) -> None:
        """TaskStage4 全部完成后的底盘收尾动作。"""
        self.get_logger().info(
            'TaskStage4 收尾动作开始：先远离桌边，再原地转向 F 区方向。'
        )
        self._return_arm_home_best_effort(f'任务完成，回到初始位姿 ')
        self.nav_task.move_xy_only(
            0.0,
            -0.4,
            duration_sec=1.0,
            max_speed=0.45,
        )
        self.nav_task.exit_workspace_local_mode()
        self.nav_task.rotate_in_place(0.9, duration_sec=4.0)
        self.nav_task.stop()
        self.get_logger().info('TaskStage4 收尾动作完成。')

    def TaskStage3(self) -> None:
        """第三阶段：E 区四点扫码建表，期间只做 x 方向微调。"""
        if self.scan_task is None:
            raise RuntimeError('scan_task is not initialized')

        self.get_logger().info(
            'TaskStage3 开始：先将机械臂切到 observe_e，然后执行四次 x 方向微调 + 扫码。'
        )
        self.get_logger().info(
            'TaskStage3 参数: '
            'scan_slots=[E1, E2, E3, E4], '
            'x_tol=0.08, max_attempts=8, step_time=0.35s, '
            'scan_timeout=5.0s'
        )

        scan_records: list[dict] = []
        scan_error: Exception | None = None
        try:
            self.get_logger().info('TaskStage3 第一步：机械臂移动到 observe_e')
            if not self.xarm.move_arm_to_target('observe_e'):
                raise RuntimeError('failed to move arm to observe_e before QR scan')

            for slot_name in ['E1', 'E2', 'E3', 'E4']:
                self.get_logger().info(f'TaskStage3 扫描点位: {slot_name}')
                self.get_logger().info(
                    f'TaskStage3 {slot_name}: 开始 x 方向微调, '
                    'target_yaw=-3.140'
                )
                if not self.nav_task.local_adjust_x_to_point(
                    slot_name,
                    max_attempts=10,
                    step_time_sec=0.35,
                    settle_sec=0.08,
                    min_linear_speed=0.22,
                    max_linear_speed=0.32,
                ):
                    raise RuntimeError(f'failed to adjust x for {slot_name}')
                self.get_logger().info(
                    f'TaskStage3 {slot_name}: x 方向微调完成，开始 y 方向收尾'
                )
                self.get_logger().info(
                    f'TaskStage3 {slot_name}: 执行扫码前 y 方向收尾校正 '
                    '(y_tol=0.06, max_attempts=10, step_time=0.35s)'
                )
                if not self.nav_task.local_adjust_y_to_point(
                    slot_name,
                    y_tol=0.06,
                    max_attempts=10,
                    step_time_sec=0.35,
                    settle_sec=0.10,
                    min_linear_speed=0.20,
                    max_linear_speed=0.30,
                ):
                    raise RuntimeError(f'failed to align y for {slot_name} before scan')
                self.get_logger().info(
                    f'TaskStage3 {slot_name}: y 方向收尾完成，开始扫码前 yaw 收尾'
                )
                self.get_logger().info(
                    f'TaskStage3 {slot_name}: 执行扫码前 yaw 收尾校正 '
                    '(yaw_tol=0.06, max_attempts=4, step_time=0.25s)'
                )
                if not self.nav_task.fine_align_yaw_only_to_point(
                    slot_name,
                    yaw_tol=0.06,
                    max_attempts=4,
                    step_time_sec=0.25,
                    settle_sec=0.05,
                    min_angular_speed=0.18,
                    max_angular_speed=0.28,
                ):
                    raise RuntimeError(f'failed to align yaw for {slot_name} before scan')
                self.get_logger().info(
                    f'TaskStage3 {slot_name}: 扫码前位姿收尾完成，开始扫码'
                )
                scan_result = self.scan_task.scan_and_record(slot_name=slot_name)
                scan_records.append(scan_result)
                latest = scan_records[-1]
                self.get_logger().info(
                    'TaskStage3 '
                    f'{slot_name}: 扫描完成, '
                    f'marker_id={latest.get("marker_id")}, '
                    f'qr={latest.get("qr_text")}, '
                    f'depth={latest.get("depth"):.3f}m'
            )

            slot_to_aruco = self.scan_task.get_slot_info()
            if self.use_dynamic_e_mapping:
                self.get_logger().info('TaskStage3 使用动态扫码映射')
                slot_to_class, class_to_slot = self._build_qr_slot_runtime_map(slot_to_aruco)
            else:
                self.get_logger().info('TaskStage3 使用固定物品映射')
                slot_to_class, class_to_slot = self._build_fixed_qr_slot_runtime_map()
            self._write_qr_slot_runtime_map(
                slot_to_aruco=slot_to_aruco,
                slot_to_class=slot_to_class,
                class_to_slot=class_to_slot,
            )
            self.scan_result = ScanResult(
                success=True,
                slot_info=slot_to_aruco,
                class_to_slot=class_to_slot,
                scan_records=scan_records,
                output_file=self.qr_slot_map_runtime_file,
                stage='done',
            )
            self.get_logger().info(f'TaskStage3 槽位到 ArUco 映射: {slot_to_aruco}')
            self.get_logger().info(f'TaskStage3 槽位到物品映射: {slot_to_class}')
            self.get_logger().info(f'TaskStage3 物品到槽位映射: {class_to_slot}')
            if not self.use_dynamic_e_mapping:
                self.get_logger().info(
                    'TaskStage3 固定物品映射表: '
                    f'{self.fixed_slot_to_class_map}'
                )
            self._inject_scan_mapping(self.scan_result)
        except Exception as exc:  # noqa: BLE001
            scan_error = exc
            self.get_logger().error(
                'TaskStage3 失败: '
                f'{exc}; 已完成扫描记录数={len(scan_records)}; '
                f'当前已识别槽位={self.scan_task.get_slot_info()}'
            )
            self.scan_result = ScanResult(
                success=False,
                slot_info=self.scan_task.get_slot_info(),
                class_to_slot={},
                scan_records=scan_records,
                output_file=self.qr_slot_map_runtime_file,
                stage='scan',
                error_message=str(exc),
            )
        finally:
            try:
                if scan_error is None:
                    self.get_logger().info('TaskStage3 结束前，将机械臂回到 hold 位')
                    if not self.xarm.move_arm_to_target('hold'):
                        self.get_logger().warn('failed to move arm back to hold after TaskStage3')
                else:
                    self._return_arm_home_best_effort(f'TaskStage3 失败: {scan_error}')
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'failed to move arm after TaskStage3: {exc}')

        if scan_error is not None:
            raise RuntimeError(f'Scan stage failed: {scan_error}') from scan_error
        self.get_logger().info(
            'TaskStage3 完成。'
            f' 扫描记录数={len(scan_records)}; '
            f'最终槽位映射={self.scan_result.slot_info if self.scan_result else {}}'
        )

    def TaskStage4(self) -> None:
        """第四阶段：按 D1 / D2 / D3 / D4 顺序执行抓放循环。"""
        if self.scan_result is None:
            raise RuntimeError('scan_result is not available, run TaskStage3 first')

        self.get_logger().info('TaskStage4 开始：D1 / D2 / D3 / D4 抓放循环。')
        self.get_logger().info(
            'TaskStage4 参数: '
            f'retry_count={self.stage4_retry_count}, '
            f'retry_delay={self.stage4_retry_delay_sec:.1f}s, '
            f'grasp_points={list(self.grasp_cycle_points)}'
        )
        stage4_error: Exception | None = None
        try:
            for d_point in self.grasp_cycle_points:
                self.get_logger().info(f'TaskStage4 {d_point}: 进入完整抓放循环')
                self._run_pick_and_place_cycle_with_retry(d_point)
            self._run_stage4_exit_maneuver()
            self.get_logger().info('TaskStage4 完成。')
        except Exception as exc:  # noqa: BLE001
            stage4_error = exc
            self.get_logger().error(f'TaskStage4 失败: {exc}')
            raise
        finally:
            if stage4_error is not None:
                self._return_arm_home_best_effort(f'TaskStage4 失败: {stage4_error}')

    def TaskStage5(self) -> None:
        """第五阶段：导航到 F 区收尾。"""
        self.get_logger().info('TaskStage5 开始：导航到 F 区。')
        self._navigate_point('F')
        self.get_logger().info('TaskStage5 完成。')

    def run_to_e_area(self, e_scan_points: list[str] | None = None) -> None:
        """兼容旧入口：保留原本的 A / B / C 导航流程。"""
        _ = e_scan_points
        for point_name in ['A', 'B', 'C']:
            self._navigate_point(point_name)
        self.get_logger().info('已到达 E 区入口阶段。')


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Run the mission main task.',
        allow_abbrev=False,
    )
    parser.add_argument(
        '--waypoint-file',
        default=_default_waypoint_file(),
        help='path to waypoints.yaml',
    )
    parser.add_argument(
        '--aruco-item-map-file',
        default=_default_aruco_item_map_file(),
        help='path to aruco_item_map.yaml',
    )
    parser.add_argument(
        '--qr-slot-map-runtime-file',
        default=_default_qr_slot_map_runtime_file(),
        help='path to qr_slot_map_runtime.yaml',
    )
    parser.add_argument(
        '--arm-pose-file',
        default=os.path.join(
            get_package_share_directory('mission'),
            'config',
            'arm_pose.yaml',
        ),
        help='path to arm_pose.yaml',
    )
    parser.add_argument(
        '--camera-config-file',
        default=os.path.join(
            get_package_share_directory('mission'),
            'config',
            'camera_config.yaml',
        ),
        help='path to camera_config.yaml',
    )
    parser.add_argument(
        '--nav2-wait-timeout-sec',
        type=float,
        default=60.0,
        help='timeout for Nav2 to become active',
    )
    parser.add_argument(
        '--nav-timeout-sec',
        type=float,
        default=120.0,
        help='timeout for each navigation goal',
    )
    parser.add_argument(
        '--stage4-retry-count',
        type=int,
        default=2,
        help='retry count for each D->E pick-and-place cycle',
    )
    parser.add_argument(
        '--stage4-retry-delay-sec',
        type=float,
        default=1.0,
        help='delay between stage4 retries',
    )
    parser.add_argument(
        '--use-dynamic-e-mapping',
        action='store_true',
        help='use dynamic E-slot mapping from QR scan instead of the fixed mapping',
    )
    parser.add_argument(
        '--stop-after-stage',
        type=int,
        default=5,
        choices=(1, 2, 3, 4, 5),
        help='stop the mission after the given stage number',
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args, _ = _build_parser().parse_known_args(argv)

    waypoint_path = Path(args.waypoint_file).expanduser()
    if not waypoint_path.is_file():
        raise FileNotFoundError(f'waypoint file not found: {waypoint_path}')

    rclpy.init(args=[])
    node = Maintask(
        waypoint_file=str(waypoint_path),
        aruco_item_map_file=str(Path(args.aruco_item_map_file).expanduser()),
        qr_slot_map_runtime_file=str(Path(args.qr_slot_map_runtime_file).expanduser()),
        arm_pose_file=str(Path(args.arm_pose_file).expanduser()),
        camera_config_file=str(Path(args.camera_config_file).expanduser()),
        nav2_wait_timeout_sec=args.nav2_wait_timeout_sec,
        nav_timeout_sec=args.nav_timeout_sec,
        stage4_retry_count=args.stage4_retry_count,
        stage4_retry_delay_sec=args.stage4_retry_delay_sec,
        use_dynamic_e_mapping=args.use_dynamic_e_mapping,
    )

    try:
        stages = [
            node.TaskStage1,
            node.TaskStage2,
            node.TaskStage3,
            node.TaskStage4,
            node.TaskStage5,
        ]
        for index, stage in enumerate(stages, start=1):
            stage()
            if index >= args.stop_after_stage:
                node.get_logger().info(
                    f'Mission stopped after stage {index} by request.'
                )
                break
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
