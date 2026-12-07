import json
from types import SimpleNamespace
from unittest.mock import MagicMock

from arm_control.diagnostics import TransitionLog
from arm_teleop.arm_client import ArmClient


def test_transmit_logging_keeps_motion_edges_not_every_heartbeat():
    logger = MagicMock()
    client = SimpleNamespace(session='test', sequence=0, pub=MagicMock(), trace=TransitionLog(logger))
    for _ in range(20):
        ArmClient.send(client, 'jog', arm=[0]*6, base=[0]*3)
    logger.info.assert_called_once()
    ArmClient.send(client, 'jog', arm=[.01, 0, 0, 0, 0, 0], base=[0]*3)
    assert logger.info.call_count == 2
    command = json.loads(client.pub.publish.call_args.args[0].data)
    assert command['seq'] == 21 and command['arm'][0] == .01
