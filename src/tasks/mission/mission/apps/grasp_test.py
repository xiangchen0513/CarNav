from __future__ import annotations

import argparse
import json
import time
from threading import Event

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class GraspTestNode(Node):
    def __init__(
        self,
        hold_sec: float = 2.0,
        observe_pose: str = 'observe_d',
    ) -> None:
        super().__init__('grasp_test_node')

        self.hold_sec = float(hold_sec)
        self.observe_pose = str(observe_pose)
        self.last_yolo_response = ''
        self.last_task_state = ''
        self.task_state_event = Event()

        self.yolo_client = self.create_client(Trigger, '/run_yolo_detection')
        self.arm_trigger_pub = self.create_publisher(String, '/arm_trigger', 10)
        self.task_state_sub = self.create_subscription(
            String, '/arm_task_state', self._on_task_state, 10
        )

    @staticmethod
    def _normalize_observe_pose_name(name: str) -> str:
        value = name.strip()
        if value in ('left', 'left_view', 'right', 'right_view'):
            return 'observe_d'
        return value

    def _on_task_state(self, msg: String) -> None:
        self.last_task_state = msg.data
        self.task_state_event.set()

    def _wait_for_yolo_service(self) -> None:
        self.get_logger().info('Waiting for /run_yolo_detection service...')
        if not self.yolo_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('/run_yolo_detection service is unavailable')

    def _send_arm_command(self, command: str) -> None:
        msg = String()
        msg.data = command
        self.get_logger().info(f'Publishing arm command: {command}')
        self.arm_trigger_pub.publish(msg)

    def _wait_for_task_state(self, expected_prefix: str, pose_name: str, timeout_sec: float = 60.0) -> None:
        expected = f'{expected_prefix}@{pose_name}'
        self.get_logger().info(f'Waiting for arm task state: {expected}')
        deadline = time.monotonic() + float(timeout_sec)
        while time.monotonic() < deadline:
            if self.last_task_state == expected:
                self.get_logger().info(f'Observed arm task state: {expected}')
                return
            self.task_state_event.clear()
            rclpy.spin_once(self, timeout_sec=0.1)
        raise TimeoutError(f'timed out waiting for arm task state: {expected}')

    def _call_yolo_detection(self) -> dict:
        self._wait_for_yolo_service()
        self.get_logger().info('Calling /run_yolo_detection...')
        request = Trigger.Request()
        future = self.yolo_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done():
            raise TimeoutError('Timed out waiting for YOLO detection response')

        response = future.result()
        if not response.success:
            raise RuntimeError(f'YOLO detection failed: {response.message}')

        self.get_logger().info('YOLO detection succeeded')
        self.get_logger().info(f'YOLO raw response: {response.message}')
        return json.loads(response.message)

    def _send_arm_trigger(self) -> None:
        msg = String()
        msg.data = f'grasp_external_yolo@{self.last_yolo_response}'
        self.get_logger().info('Publishing arm trigger: grasp_external_yolo + YOLO JSON')
        self.get_logger().info(f'Arm trigger payload: {msg.data}')
        self.arm_trigger_pub.publish(msg)

    def _run_single_grasp_cycle(self, pose_name: str) -> None:
        normalized_pose = self._normalize_observe_pose_name(pose_name)
        self._send_arm_command(f'arm_pose@{normalized_pose}')
        self._wait_for_task_state('move_named_pose_done', normalized_pose)

        result = self._call_yolo_detection()
        self.last_yolo_response = json.dumps(result, ensure_ascii=False)
        class_name = result.get('class_name')
        confidence = result.get('confidence')
        depth = result.get('depth')
        center_px = result.get('center_px')
        bbox = result.get('bbox')
        position_m = result.get('position_m')
        self.get_logger().info('YOLO summary:')
        self.get_logger().info(f'  class_name: {class_name}')
        self.get_logger().info(f'  confidence: {confidence}')
        self.get_logger().info(f'  depth: {depth}')
        self.get_logger().info(f'  center_px: {center_px}')
        self.get_logger().info(f'  bbox: {bbox}')
        self.get_logger().info(f'  position_m: {position_m}')

        self._send_arm_trigger()
        self._wait_for_task_state('grasp_done', normalized_pose, timeout_sec=90.0)

    def run(self) -> int:
        observe_pose = self._normalize_observe_pose_name(self.observe_pose)
        self.get_logger().info(f'Start single grasp test: {observe_pose}')
        self._run_single_grasp_cycle(observe_pose)

        if self.hold_sec > 0.0:
            self.get_logger().info(
                f'Hold node for {self.hold_sec:.1f} seconds after the grasp test'
            )
            time.sleep(self.hold_sec)
        return 0


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Test YOLO recognition and grasp flow.',
        allow_abbrev=False,
    )
    parser.add_argument(
        '--hold-sec',
        type=float,
        default=2.0,
        help='keep the node alive after publishing the trigger',
    )
    parser.add_argument(
        '--observe-pose',
        default='observe_d',
        help='named observe pose to use, default: observe_d',
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args, _ = _build_parser().parse_known_args(argv)

    rclpy.init(args=[])
    node = GraspTestNode(
        hold_sec=args.hold_sec,
        observe_pose=args.observe_pose,
    )

    try:
        return node.run()
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
