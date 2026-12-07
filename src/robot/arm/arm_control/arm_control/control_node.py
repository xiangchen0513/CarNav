import json
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from arm_sdk.connection_lock import ControllerLock

from .configuration import load_config
from .motion_guard import MotionGuard, Rejected
from .diagnostics import TransitionLog


class ArmControlNode(Node):
    def __init__(self):
        super().__init__('arm_control')
        path = self.declare_parameter('config_file', '').value
        config = load_config(path)
        config['allow_motion'] = self.declare_parameter('allow_motion', config['allow_motion']).value
        config['xarm_ip'] = self.declare_parameter('xarm_ip', config['xarm_ip']).value
        mock = self.declare_parameter('mock', False).value
        if type(config['allow_motion']) is not bool or type(mock) is not bool:
            raise ValueError('allow_motion and mock must be booleans')
        self.interface_lock = ControllerLock(
            'arm-control-interface-domain-' + os.environ.get('ROS_DOMAIN_ID', '0'))
        self.base_topic = '/teleop_mock/cmd_vel' if mock else '/cmd_vel'
        # Only a legacy mobile lease owns a chassis publisher. Arm-only
        # monitoring/teleop must not reserve /cmd_vel.
        self.base_pub = None
        try:
            if mock:
                from .mock_backend import MockBackend
                backend = MockBackend(config)
            else:
                from .sdk_backend import SDKBackend
                backend = SDKBackend(config)
        except BaseException:
            self.interface_lock.close()
            raise
        self.backend = backend
        self.guard = MotionGuard(backend, config, self.publish_base)
        self.trace = TransitionLog(self.get_logger())
        self.joint_fault_signature = None
        self.last_motion_trace = 0.0
        self.last_tick_started = time.monotonic()
        self.last_tick_finished = self.last_tick_started
        self.last_tick_timing_log = 0.0
        self.status_pub = self.create_publisher(String, '/arm/teleop/status', 1)
        self.joints_pub = self.create_publisher(
            JointState, '/teleop_mock/joint_states' if mock else '/joint_states', 1)
        self.mock = mock
        # Latest intent only; the protocol also rejects stale/out-of-order messages.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/arm/teleop/command', self.command, qos)
        self.create_service(Trigger, '/arm/stop', self.stop)
        self.create_service(Trigger, '/arm_clear_error', self.clear_error)
        self.timer = self.create_timer(1 / config['control_rate_hz'], self.tick,
                                      clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'Arm backend={"MOCK" if mock else "REAL"}, allow_motion={config["allow_motion"]}; '
            'startup is read-only, no home/TCP/load writes')

    def competing_base(self):
        return self.count_publishers(self.base_topic) > int(self.base_pub is not None)

    def sync_base_publisher(self):
        if self.guard.mobile and self.base_pub is None:
            self.base_pub = self.create_publisher(Twist, self.base_topic, 1)
        elif not self.guard.mobile and self.base_pub is not None:
            self.destroy_publisher(self.base_pub)
            self.base_pub = None

    def publish_base(self, values):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, values)
        self.base_pub.publish(msg)

    def command(self, message):
        action = 'invalid'
        try:
            if len(message.data) > 2048:
                raise Rejected('Oversized command')
            command = json.loads(message.data)
            action = command.get('action', 'invalid') if isinstance(command, dict) else 'invalid'
            self.guard.command(command, self.competing_base())
            self.sync_base_publisher()
            if action == 'jog':
                self.trace.emit('jog', f'[RX jog accepted] enabled={self.guard.enabled} '
                                f'arm(m/s,rad/s)={self.guard.arm}, base={self.guard.base}')
            else:
                self.get_logger().info(f'[RX accepted] action={action}, seq={command["seq"]}; '
                                       f'{self.guard.message}')
        except (Rejected, ValueError, TypeError) as exc:
            self.guard.message = f'Rejected: {exc}'
            self.trace.emit('rejected', f'[RX rejected] action={action}: {exc}', 'warning', repeat_sec=2)
        except Exception as exc:
            self.guard.disarm(f'SDK command failed: {exc}')
            self.trace.emit('command_error', f'[SDK command failed] action={action}: {exc}', 'error', repeat_sec=2)

    def tick(self):
        started = time.monotonic()
        interval = started-self.last_tick_started
        gap = started-self.last_tick_finished
        self.last_tick_started = started
        self.guard.tick(self.competing_base())
        self.sync_base_publisher()
        guard_done = time.monotonic()
        status = self.guard.status()
        status.update(mock=self.mock, sent_at=time.monotonic())
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
        state = status['feedback']
        self.log_status(status)
        if state and time.monotonic()-state['received'] <= self.guard.config['feedback_timeout_sec']:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = [f'xarm_joint{i}' for i in range(1, 7)]
            msg.position = state['joints']
            self.joints_pub.publish(msg)
        finished = time.monotonic()
        slow = interval > .15 or finished-started > .08
        if finished-self.last_tick_timing_log >= (1.0 if slow else 5.0):
            self.last_tick_timing_log = finished
            self.trace.emit('tick_timing',
                            f'[DRIVER timing] interval_ms={interval*1000:.1f}, '
                            f'guard_sdk_ms={(guard_done-started)*1000:.1f}, '
                            f'publish_log_ms={(finished-guard_done)*1000:.1f}, gap_ms={gap*1000:.1f}',
                            'warning' if slow else 'info')
        self.last_tick_finished = time.monotonic()

    def log_status(self, status):
        state = status['feedback'] or {}
        if (state.get('connected') and 0 <= time.monotonic() - state['received']
                <= self.guard.config['feedback_timeout_sec']):
            faults = state.get('servo_faults', {})
            signature = (state.get('error'), faults)
            if signature != self.joint_fault_signature and (signature[0] or faults):
                self.get_logger().warning(
                    f'[JOINT diagnostic] controller_error={signature[0]}, '
                    f'servo(status,code)={faults}, joint_volts={state.get("joint_volts")}')
            self.joint_fault_signature = signature
        self.trace.emit('status',
                        f'[STATE] enabled={status["enabled"]}, enabling={status["enabling"]}, '
                        f'stop_pending={status["stop_pending"]}, owner={status["owner"]}, '
                        f'mode={state.get("mode")}, state={state.get("state")}, '
                        f'error={state.get("error")}, warning={state.get("warning")}, '
                        f'queued={state.get("queued")}, stop_ok={status["stop_ok"]}; {status["message"]}',
                        'warning' if not status['stop_ok'] or state.get('error') or not status['enabled'] else 'info')
        velocity = status['diagnostics']['last_velocity']
        if velocity:
            self.trace.emit('velocity', f'[BACKEND velocity] arm(m/s,rad/s)={velocity["arm"]}; '
                            f'result={velocity["result"]} (acceptance is NOT proof of motion)',
                            'error' if velocity['result'].startswith('failed') else 'info')
        now = time.monotonic()
        if status['enabled'] and any(self.guard.arm + self.guard.base) and now-self.last_motion_trace >= 1:
            self.last_motion_trace = now
            self.get_logger().info(
                f'[MOTION feedback] seq={self.guard.sequence}, backend={"MOCK" if self.mock else "REAL"}, '
                f'velocity_count={self.guard.velocity_count}, pose(mm,rad)={state.get("pose_mm_rad")}, '
                f'joints(rad)={state.get("joints")}, stationary={state.get("stationary")}')

    def stop(self, request, response):
        self.guard.disarm('External software stop; Enable required', force_stop=True)
        response.success = self.guard.stop_ok and not self.guard.stop_pending
        response.message = self.guard.message + ('; STOP pending behind in-flight SDK call' if self.guard.stop_pending else '')
        return response

    def clear_error(self, request, response):
        try:
            if self.guard.owner:
                raise Rejected('Teleop owns the arm; use Num5 in that window or release control')
            if self.guard.enable_operation is not None:
                raise Rejected('Enable/STOP cleanup pending; cannot clear errors')
            state = self.guard.feedback(allow_error=True)
            self.guard.require_stopped(state)
            self.backend.clear_error()
            response.success = True
            response.message = 'Clear-error commands accepted; no enable, home or automatic resume'
        except Exception as exc:
            response.success, response.message = False, str(exc)
        return response

    def close(self):
        try:
            self.guard.disarm('Driver shutdown', release=True)
            if self.guard.enable_operation is not None:
                self.get_logger().warning('Waiting for in-flight enable cancellation/STOP before disconnecting SDK')
                self.guard.finish_shutdown()
            if not self.guard.stop_ok:
                self.get_logger().error(f'Shutdown STOP failed: {self.guard.message}')
        finally:
            try:
                self.backend.close()
            finally:
                self.interface_lock.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArmControlNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.close()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
