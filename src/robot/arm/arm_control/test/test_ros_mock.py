import json
import os
import time
import uuid
import threading

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from arm_control.control_node import ArmControlNode
from arm_control.mock_backend import MockBackend


@pytest.mark.skipif(os.environ.get('ARM_TEST_ROS') != '1', reason='opt-in isolated ROS domain')
@pytest.mark.parametrize('initial_state', [4, 5])
def test_mock_protocol_watchdog_and_chassis_output(initial_state):
    rclpy.init(args=['--ros-args', '-p', 'mock:=true', '-p', 'allow_motion:=true'])
    node = ArmControlNode()
    peer = rclpy.create_node('teleop_test_peer')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    statuses, base = [], []
    peer.create_subscription(String, '/arm/teleop/status', lambda msg: statuses.append(json.loads(msg.data)), 10)
    peer.create_subscription(Twist, '/teleop_mock/cmd_vel', lambda msg: base.append(msg), 10)
    publisher = peer.create_publisher(String, '/arm/teleop/command', 1)
    owner = str(uuid.uuid4())
    sequence = 0

    def wait_for(condition, seconds=3):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=0.01)
            if condition():
                return
        raise AssertionError('Timed out waiting for mock driver')

    def send(action, **extra):
        nonlocal sequence
        sequence += 1
        publisher.publish(String(data=json.dumps(dict(
            action=action, session=owner, seq=sequence, sent_at=time.monotonic(), **extra))))

    try:
        wait_for(lambda: statuses and publisher.get_subscription_count() == 1)
        assert node.mock and node.base_topic != '/cmd_vel'
        assert not node.backend.calls
        node.backend.state = initial_state
        send('claim', mobile=True)
        wait_for(lambda: node.guard.owner == owner)
        send('enable')
        wait_for(lambda: node.guard.enabled)
        if initial_state == 5:
            assert node.backend.calls[:2] == ['stop', 'enable']
        stops_before_jog = node.backend.calls.count('stop')
        assert statuses[-1]['limits']['gripper_speed'] == 5000
        send('open', speed=600)
        wait_for(lambda: node.backend.gripper_speed == 600)
        assert ('gripper', node.guard.config['gripper_open']) in node.backend.calls
        assert node.guard.config['gripper_default_speed'] == 1500
        send('jog', arm=[0.01, 0, 0, 0, 0, 0], base=[0.1, 0, 0])
        wait_for(lambda: any(msg.linear.x > 0 for msg in base))
        wait_for(lambda: any(s['diagnostics']['last_velocity'] and
                            s['diagnostics']['last_velocity']['arm'][0] > 0 for s in statuses))
        moving = next(s for s in statuses if s['diagnostics']['last_velocity'] and
                      s['diagnostics']['last_velocity']['arm'][0] > 0)
        assert moving['diagnostics']['last_velocity']['result'] == 'code=0'
        assert moving['diagnostics']['velocity_count'] > 0
        # GUI focus loss now sends zero jogs instead of STOP. Keep the lease
        # alive beyond its timeout, then resume only with a new direction input.
        until = time.monotonic() + .6
        last_zero = 0
        while time.monotonic() < until:
            if time.monotonic() - last_zero >= .04:
                send('jog', arm=[0]*6, base=[0]*3)
                last_zero = time.monotonic()
            executor.spin_once(timeout_sec=.01)
        assert node.guard.enabled and node.guard.owner == owner
        assert node.guard.arm == [0]*6 and node.guard.base == [0]*3
        assert base[-1].linear.x == 0 and node.backend.calls.count('stop') == stops_before_jog
        send('jog', arm=[0.01, 0, 0, 0, 0, 0], base=[0.1, 0, 0])
        wait_for(lambda: base[-1].linear.x > 0)
        wait_for(lambda: node.guard.owner is None and not node.guard.enabled)
        wait_for(lambda: base and base[-1].linear.x == 0)
        assert node.backend.calls[-1] == 'stop'
        assert not node.guard.enabled
        # A late input cannot revive an expired session.
        send('jog', arm=[0.01]*6, base=[0.1, 0, 0])
        wait_for(lambda: 'lease' in node.guard.message)
        assert not node.guard.enabled
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()


@pytest.mark.skipif(os.environ.get('ARM_TEST_ROS') != '1', reason='opt-in isolated ROS domain')
@pytest.mark.parametrize('cancel', [False, True])
def test_slow_enable_does_not_block_ros_feedback_or_stop(monkeypatch, cancel):
    proceed = threading.Event()
    original = MockBackend.enable

    def slow_enable(self, cancelled):
        if not proceed.wait(4):
            raise RuntimeError('test enable delay timed out')
        original(self, cancelled)

    monkeypatch.setattr(MockBackend, 'enable', slow_enable)
    rclpy.init(args=['--ros-args', '-p', 'mock:=true', '-p', 'allow_motion:=true'])
    node = ArmControlNode()
    peer = rclpy.create_node('slow_enable_test_peer')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    statuses = []
    peer.create_subscription(String, '/arm/teleop/status', lambda msg: statuses.append(json.loads(msg.data)), 10)
    publisher = peer.create_publisher(String, '/arm/teleop/command', 1)
    owner = str(uuid.uuid4())
    sequence = 0

    def send(action, **extra):
        nonlocal sequence
        sequence += 1
        publisher.publish(String(data=json.dumps(dict(
            action=action, session=owner, seq=sequence, sent_at=time.monotonic(), **extra))))

    def pump_until(condition, heartbeat=False):
        deadline = time.monotonic() + 2
        last_heartbeat = 0
        while time.monotonic() < deadline:
            if heartbeat and time.monotonic()-last_heartbeat > .05:
                send('jog', arm=[0]*6, base=[0]*3)
                last_heartbeat = time.monotonic()
            executor.spin_once(timeout_sec=.01)
            if condition():
                return
        raise AssertionError('mock ROS progress stalled')

    try:
        pump_until(lambda: statuses and publisher.get_subscription_count() == 1)
        send('claim', mobile=False)
        pump_until(lambda: node.guard.owner == owner)
        send('enable')
        pump_until(lambda: node.guard.enabling)
        # More than the old 0.5-second feedback watchdog, while SDK enable is blocked.
        pump_until(lambda: len([s for s in statuses if s['enabling']]) >= 16, heartbeat=True)
        assert node.guard.enabling and not node.guard.enabled
        assert not node.backend.calls
        stamps = [s['sent_at'] for s in statuses if s['enabling']]
        assert max(b-a for a, b in zip(stamps, stamps[1:])) < .5
        if cancel:
            send('stop')
            pump_until(lambda: node.guard.stop_pending)
            assert not node.guard.enabling and not node.guard.enabled
            assert not proceed.is_set()  # STOP handled before slow SDK call returned.
        proceed.set()
        pump_until(lambda: node.guard.enable_operation is None, heartbeat=True)
        assert node.guard.enabled is (not cancel)
        if cancel:
            assert node.backend.calls == ['stop']
        else:
            assert node.backend.mode == 5 and node.backend.state == 1
    finally:
        proceed.set()
        node.close()
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()
