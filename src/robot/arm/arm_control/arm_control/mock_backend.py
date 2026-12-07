import time
from .enable_operation import check_cancelled
from .configuration import checked_gripper_speed


class MockBackend:
    """No SDK import or socket connection. For protocol/UI tests, not physics."""

    def __init__(self, config):
        self.config = config
        self.mode = 0
        self.state = 4
        self.error = 0
        self.pose = [200.0, 0.0, 300.0, 3.14159265, 0.0, 0.0]
        self.speeds = [0.0] * 6
        self.expiry = self.last_update = time.monotonic()
        self.last_motion = 0.0
        self.gripper_target = None
        self.gripper_speed = config['gripper_default_speed']
        self.calls = []

    def snapshot(self):
        now = time.monotonic()
        dt = max(0, min(now, self.expiry) - self.last_update)
        for index, value in enumerate(self.speeds):
            self.pose[index] += value * dt * (1000 if index < 3 else 1)
        if dt and any(self.speeds):
            self.last_motion = now
        self.last_update = now
        return dict(received=now, connected=True, state=self.state, mode=self.mode,
                    error=self.error, warning=0, queued=0, joints=[0.0] * 6,
                    pose_mm_rad=list(self.pose), tcp_offset_mm_rad=[0.0] * 6,
                    tcp_load=[0.82, [0, 0, 0]], firmware='MOCK, NOT HARDWARE',
                    stationary=now-self.last_motion >= self.config['stationary_time_sec'])

    def enable(self, cancel):
        check_cancelled(cancel)
        self.calls.append('enable')
        self.mode, self.state = 5, 1

    def velocity(self, speeds):
        self.snapshot()
        self.speeds = list(speeds)
        self.expiry = time.monotonic() + self.config['controller_duration_sec']
        self.calls.append(('velocity', list(speeds)))
        return 0

    def stop(self):
        self.snapshot()
        self.speeds = [0.0] * 6
        self.state = 4
        self.calls.append('stop')

    def clear_error(self):
        self.error = 0
        self.calls.append('clear_error')

    def gripper(self, opening, speed=None):
        self.gripper_speed = checked_gripper_speed(self.config, self.config['gripper_default_speed'] if speed is None else speed)
        self.gripper_target = self.config['gripper_open' if opening else 'gripper_close']
        self.calls.append(('gripper', self.gripper_target))

    def close(self):
        self.calls.append('close')
