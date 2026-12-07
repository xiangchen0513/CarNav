"""GUI-thread arm command pump. The arm driver owns the SDK."""
import time

from arm_teleop.arm_input import ARM_KEYS, ArmInput
from .chassis_gate import ChassisPort


class TeleopControl:
    def __init__(self, client):
        self.client = client
        self.input = ArmInput()
        self.gripper_percent = 100
        self.phase = 'idle'
        self.edge = None
        self.edge_ack = None
        self.seq = -1
        self.sent = 0.
        self.reason = ''
        self.last_tick = time.monotonic()

    @property
    def status(self):
        return self.client.status if self.client.fresh() else {}

    def allowed(self):
        s = self.status
        return (self.phase == 'live' and self.client.owns() and s.get('allow_motion')
                and s.get('stop_ok') and s['enabled'] and self.valid_feedback(s))

    @staticmethod
    def valid_feedback(s):
        fb = s.get('feedback') or {}
        return fb.get('connected') and 0 <= time.monotonic() - fb.get('received', 0) <= .5

    def can_claim(self):
        s = self.status
        return (self.phase == 'idle' and 'nenter' not in self.input.pressed and
                'base_only' in s and s.get('allow_motion') and not s['owner']
                and s.get('stop_ok') and not s.get('stop_pending') and self.valid_feedback(s))

    def request(self, action):
        if action == 'claim':
            if self.can_claim():
                self.phase, self.reason = 'claim', ''
                self.input.cancel()
        elif action in ('arm_stop', 'stop', 'release'):
            self.input.cancel()
            self.edge = None
            self.edge_ack = None
            if self.phase not in ('stop', 'stop_ack', 'settle', 'release_ack'):
                self.phase = 'stop' if self.client.owns() else 'idle'
        elif action == 'clear_error' and self.phase in ('live', 'fault') and self.client.owns():
            self.edge = action
        elif action in ('open', 'close') and self.allowed():
            self.edge = action

    def press(self, key):
        if key == 'nenter':
            self.input.pressed.add(key)
            self.request('arm_stop')
            return
        action = self.input.press(key)
        if key in ARM_KEYS and (not self.allowed() or 'nenter' in self.input.pressed):
            self.input.active.discard(key)
        if action and (action == 'clear_error' or self.allowed()):
            self.request(action)

    def neutral(self):
        self.input.cancel()
        self.input.pressed.clear()
        self.edge = None
        if self.phase in ('claim', 'claim_ack', 'enable_ack', 'enabling'):
            self.request('stop')

    def send(self, now, action, **args):
        self.client.send(action, **args)
        self.seq, self.sent = self.client.sequence, now

    def heartbeat(self, status):
        arm, base = self.input.velocity(status['limits'])
        self.client.send('jog', arm=arm if self.allowed() else [0.] * 6, base=base)

    def tick(self, now):
        self.client.refresh()
        if now - self.last_tick > .2:
            self.neutral()
            self.request('stop')
        self.last_tick = now
        s = self.status
        if not self.allowed():
            self.input.active.difference_update(ARM_KEYS)
        if not s or 'base_only' not in s:
            self.input.cancel()
            self.phase, self.edge = 'idle', None
            return
        owns = self.client.owns()
        ack = owns and s['diagnostics']['sequence'] >= self.seq
        if self.phase == 'claim':
            self.phase = 'idle'
            if self.can_claim():
                self.send(now, 'claim', mobile=False)
                self.phase = 'claim_ack'
            return
        if self.phase == 'claim_ack':
            if ack and s.get('allow_motion') and s.get('stop_ok') and self.valid_feedback(s):
                if (s.get('feedback') or {}).get('error'):
                    self.phase, self.reason = 'fault', '控制器故障，请排除原因后清错并重新获取控制权'
                    return
                self.send(now, 'enable')
                self.phase = 'enable_ack'
            elif now - self.sent > .2 or s['owner'] and not owns:
                self.phase, self.reason = 'idle', '申请未确认：' + s.get('message', '')
            return
        if not owns:
            self.phase, self.edge = 'idle', None
            self.edge_ack = None
            return
        if self.phase == 'idle':
            # A late claim/feedback after cancellation must never start an enable.
            self.phase = 'stop'
        if self.phase == 'enable_ack':
            if not ack:
                if now - self.sent > .15:
                    self.phase, self.reason = 'stop', '使能请求未确认'
                return
            self.phase = 'enabling'
        if self.phase == 'enabling':
            if s['enabled'] and s['stop_ok'] and self.valid_feedback(s):
                self.phase = 'live'
            elif not s['enabling']:
                self.phase, self.reason = 'fault', '使能失败：' + s.get('message', '')
        if self.phase == 'live' and not self.allowed():
            self.phase, self.reason = 'fault', '运动已禁止：' + s.get('message', '')
        if self.phase == 'stop':
            self.send(now, 'arm_stop')
            self.phase = 'stop_ack'
            return
        if self.phase == 'stop_ack':
            if not ack:
                if now - self.sent > .1:
                    self.phase = 'stop'
                return
            self.phase = 'settle'
        if self.phase == 'settle':
            fb = s.get('feedback') or {}
            if not s['stop_ok']:
                self.phase, self.reason = 'fault', '停止失败，请使用物理急停并检查驱动'
            elif (not s['enabled'] and not s['enabling'] and not s['stop_pending']
                  and self.valid_feedback(s) and fb['received'] >= self.sent
                  and fb['state'] == 4 and fb['stationary'] and not fb['queued']):
                self.send(now, 'release')
                self.phase = 'release_ack'
                return
            elif now - self.sent > 3 and not s['stop_pending']:
                self.phase, self.reason = 'fault', '未确认停稳，不释放控制权；请检查实机'
        if self.phase == 'release_ack':
            if now - self.sent > .1:
                self.send(now, 'release')
            return
        # The driver's command queue has depth one. Do not overwrite a gripper
        # or clear-error edge with the next jog before the driver consumes it.
        if self.edge_ack:
            seq, sent = self.edge_ack
            if s['diagnostics']['sequence'] < seq and now - sent < .10:
                return
            self.edge_ack = None
        if self.edge:
            action, self.edge = self.edge, None
            if action == 'clear_error':
                self.client.send(action)
                self.edge_ack = self.client.sequence, now
                return
            if self.allowed():
                speed = max(1, round(s['limits']['gripper_speed'] * self.gripper_percent / 100))
                self.client.send(action, speed=speed)
                self.edge_ack = self.client.sequence, now
                return
        self.heartbeat(s)


class RosTeleop:
    def __init__(self):
        import rclpy
        from rclpy.context import Context
        from arm_teleop.arm_client import ArmClient

        self.context = Context()
        rclpy.init(args=[], context=self.context)
        self.client = None
        try:
            self.client = ArmClient(context=self.context)
            self.chassis_port = ChassisPort(self.client)
            self.client.start_receiver()
        except Exception:
            self.close()
            raise

    def close(self):
        try:
            if self.client is not None:
                try:
                    if self.client.owns():
                        # Stop first. On exit there is no GUI heartbeat; the
                        # driver's deadman expires the lease, never auto-enables.
                        self.client.send('arm_stop')
                finally:
                    self.client.stop_receiver()
                    self.client.destroy_node()
        finally:
            self.context.shutdown()
