"""Receive-only thread must not refresh the control lease when GUI is stalled."""

import json
import os
import time

import pytest
import rclpy
from std_msgs.msg import String

from arm_teleop.arm_client import ArmClient


@pytest.mark.skipif(os.environ.get('ARM_TEST_ROS') != '1', reason='opt-in isolated ROS domain')
def test_receiver_runs_without_gui_and_never_sends_commands():
    rclpy.init()
    client = ArmClient()
    peer = rclpy.create_node('fake_status_source')
    commands = []
    peer.create_subscription(String, '/arm/teleop/command', commands.append, 10)
    publisher = peer.create_publisher(String, '/arm/teleop/status', 1)
    client.start_receiver()
    thread = client.receiver
    try:
        deadline = time.monotonic() + 3
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(.01)
        assert publisher.get_subscription_count() == 1
        end = time.monotonic() + .7
        while time.monotonic() < end:
            now = time.monotonic()
            publisher.publish(String(data=json.dumps(dict(
                sent_at=now, owner=client.session, enabled=True, limits={},
                feedback={'connected': True, 'received': now, 'error': 0}))))
            rclpy.spin_once(peer, timeout_sec=.02)
        assert client.status is None  # GUI has not taken a snapshot yet.
        events, dropped = client.refresh()
        assert client.fresh() and client.owns() and events and dropped == 0
        assert client.sequence == 0 and not commands
        time.sleep(.55)
        assert not client.fresh()
    finally:
        client.stop_receiver()
        assert not thread.is_alive()
        client.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()
