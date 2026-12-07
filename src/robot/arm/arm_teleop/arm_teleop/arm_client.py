import json
import time
import threading
import uuid

from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from arm_control.diagnostics import TransitionLog
from .status_inbox import StatusInbox


class ArmClient(Node):
    """Receive on a worker; only the GUI thread publishes commands/heartbeats."""

    def __init__(self, *, context=None):
        super().__init__('arm_teleop_window', context=context)
        self.session = str(uuid.uuid4())
        self.sequence = 0
        self.status = None
        self.received = 0.0
        self.inbox = StatusInbox()
        self.receiver = None
        self._rx_executor = None
        self.receiver_stop = threading.Event()
        self.receiver_error = None
        self.trace = TransitionLog(self.get_logger())
        self.receive_trace = TransitionLog(self.get_logger())
        self.pub = self.create_publisher(String, '/arm/teleop/command', 1)
        self.create_subscription(String, '/arm/teleop/status', self._status, 1)

    def _status(self, message):
        try:
            value = json.loads(message.data)
            if not self.inbox.put(value):
                return
            state = value.get('feedback') or {}
            self.receive_trace.emit('status', f'[DRIVER status] mock={value.get("mock")}, '
                            f'owned={value.get("owner") == self.session}, enabled={value.get("enabled")}, '
                            f'enabling={value.get("enabling")}, stop_pending={value.get("stop_pending")}, '
                            f'mode={state.get("mode")}, state={state.get("state")}, error={state.get("error")}; '
                            f'{value.get("message")}')
        except (ValueError, KeyError, TypeError):
            return

    def start_receiver(self):
        if self.receiver is not None:
            return
        self.receiver_stop.clear()
        self.receiver_error = None
        # Node.executor is a weak-reference property; retain our own strong owner.
        self._rx_executor = SingleThreadedExecutor(context=self.context)
        self._rx_executor.add_node(self)

        def receive():
            try:
                while not self.receiver_stop.is_set() and self.context.ok():
                    self._rx_executor.spin_once(timeout_sec=.05)
            except Exception as exc:
                if not self.receiver_stop.is_set():
                    self.receiver_error = str(exc)
                    self.get_logger().error(f'Status receiver stopped: {exc}')

        self.receiver = threading.Thread(target=receive, name='arm-status-rx', daemon=False)
        self.receiver.start()

    def refresh(self):
        """GUI-thread snapshot, consistent for one UI/control iteration."""
        (self.status, self.received), events, dropped = self.inbox.take()
        return events, dropped

    def stop_receiver(self):
        if self.receiver is None:
            return
        self.receiver_stop.set()
        self._rx_executor.wake()
        self.receiver.join()
        self._rx_executor.remove_node(self)
        self._rx_executor.shutdown()
        self._rx_executor = None
        self.receiver = None

    def fresh(self):
        now = time.monotonic()
        return (self.receiver_error is None and self.status is not None
                and 0 <= now-self.received <= .5 and 0 <= now-self.status['sent_at'] <= .5)

    def owns(self):
        return self.fresh() and self.status['owner'] == self.session

    def send(self, action, **values):
        self.sequence += 1
        message = dict(session=self.session, seq=self.sequence,
                       sent_at=time.monotonic(), action=action, **values)
        self.pub.publish(String(data=json.dumps(message, allow_nan=False)))
        self.trace.emit('send', f'[TX {action}] {values}')
