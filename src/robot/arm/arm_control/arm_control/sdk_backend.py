import math
import re
import threading
import time

from arm_sdk.connection_lock import ControllerLock
from .enable_operation import check_cancelled
from .configuration import checked_gripper_speed


def check(code, operation):
    if code != 0:
        raise RuntimeError(f'{operation} failed: SDK code={code}')


def joint_diagnostics(arm):
    # Cached rich-report properties, not SDK requests on the motion thread.
    # The seventh axis and tool GPIO entries do not belong to this xArm6.
    volts = getattr(arm, 'voltages', None)
    pairs = getattr(arm, 'servo_codes', None)
    return {
        'joint_volts': [v if type(v) in (int, float) and math.isfinite(v) and v > 0 else None
                        for v in volts[:6]] if isinstance(volts, (list, tuple)) else [],
        'servo_faults': {f'J{i}': list(pair) for i, pair in enumerate(pairs[:6], 1)
                         if isinstance(pair, (list, tuple)) and len(pair) == 2
                         and all(type(v) is int for v in pair) and any(pair)}
                        if isinstance(pairs, (list, tuple)) else {},
    }


class SDKBackend:
    """SDK owner. Construction is read-only: no enable, home, TCP or load writes."""

    def __init__(self, config):
        from xarm.version import __version__
        from xarm.wrapper import XArmAPI

        if __version__ != '1.13.16':
            raise RuntimeError(f'Expected pinned SDK 1.13.16, imported {__version__}')
        self.config = config
        self._lock = threading.Lock()
        self._report = None
        self._stable_since = time.monotonic()
        self._owner_lock = ControllerLock(config['xarm_ip'])
        self.arm = None
        try:
            self.arm = XArmAPI(config['xarm_ip'], is_radian=True,
                               check_is_pause=False, check_cmdnum_limit=False)
            code, version = self.arm.get_version()
            check(code, 'get_version')
            match = re.search(r'(\d+)\.(\d+)\.(\d+)', version)
            if not match or tuple(map(int, match.groups())) < (1, 8, 0):
                raise RuntimeError(f'Firmware with velocity duration support required: {version}')
            self.version = version
            if not self.arm.register_report_callback(self._on_report):
                raise RuntimeError('Could not register SDK report callback')
        except BaseException:
            self.close()
            raise

    def _on_report(self, data):
        now = time.monotonic()
        try:
            joints = [float(x) for x in data['joints'][:6]]
            pose = [float(x) for x in data['cartesian']]
            if len(joints) != 6 or len(pose) != 6 or not all(map(math.isfinite, joints + pose)):
                return
            with self._lock:
                previous = self._report
                if previous is None:
                    self._stable_since = now
                else:
                    dt = now - previous['received']
                    if (dt <= 0 or dt > self.config['feedback_timeout_sec']
                            or max(abs(a-b) for a, b in zip(joints, previous['joints'])) > 0.005 * dt
                            or max(abs(a-b) for a, b in zip(pose[:3], previous['pose_mm_rad'][:3])) > 0.5 * dt):
                        self._stable_since = now
                self._report = {
                    'received': now, 'joints': joints, 'pose_mm_rad': pose,
                    'error': int(data['error_code']), 'warning': int(data['warn_code']),
                    'state': int(data['state']), 'queued': int(data['cmdnum']),
                    'mode': self.arm.mode,
                    'tcp_offset_mm_rad': list(self.arm.tcp_offset),
                    'tcp_load': self.arm.tcp_load,
                    'stationary': now - self._stable_since >= self.config['stationary_time_sec'],
                }
        except (KeyError, TypeError, ValueError):
            # Do not refresh feedback freshness on an invalid report.
            return

    def snapshot(self):
        with self._lock:
            if self._report is None:
                raise RuntimeError('Waiting for valid controller feedback')
            result = dict(self._report)
        result['connected'] = bool(self.arm.connected)
        result['firmware'] = self.version
        result.update(joint_diagnostics(self.arm))
        return result

    def enable(self, cancel):
        check_cancelled(cancel)
        check(self.arm.motion_enable(enable=True), 'motion_enable')
        check_cancelled(cancel)
        check(self.arm.set_mode(5), 'set_mode(5)')
        check_cancelled(cancel)
        ready_requested = time.monotonic()
        check(self.arm.set_state(0), 'set_state(0)')
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            check_cancelled(cancel)
            state = self.snapshot()
            age = time.monotonic() - state['received']
            if not state['connected'] or not 0 <= age <= self.config['feedback_timeout_sec']:
                raise RuntimeError('Controller feedback disconnected or stale during enable')
            if state['error']:
                raise RuntimeError(f"Controller error {state['error']} during enable")
            # set_state(0) requests readiness; feedback 1 is valid in velocity mode.
            # Require a report newer than the request, not cached pre-enable state.
            if (state['received'] >= ready_requested and state['mode'] == 5
                    and state['state'] in (0, 1, 2) and not state['queued']):
                return
            cancel.wait(0.01)
        raise TimeoutError('No ready velocity-mode feedback after enabling')

    def velocity(self, speeds):
        # Public command units: m/s and rad/s, SDK translation units: mm/s.
        values = [v * 1000 for v in speeds[:3]] + list(speeds[3:])
        code = self.arm.vc_set_cartesian_velocity(
            values, is_radian=True, is_tool_coord=False,
            duration=self.config['controller_duration_sec'])
        check(code, 'cartesian velocity')
        return code

    def stop(self):
        # Controller stop, not a queued position command or a return-to-home move.
        check(self.arm.set_state(4), 'set_state(4)')

    def clear_error(self):
        check(self.arm.clean_error(), 'clean_error')
        check(self.arm.clean_warn(), 'clean_warn')
        # Intentionally no automatic enable, set_state(0), or home.

    def gripper(self, opening, speed=None):
        speed = checked_gripper_speed(self.config, self.config['gripper_default_speed'] if speed is None else speed)
        check(self.arm.set_gripper_mode(0), 'set_gripper_mode')
        check(self.arm.set_gripper_enable(True), 'set_gripper_enable')
        check(self.arm.set_gripper_speed(speed), 'set_gripper_speed')
        target = self.config['gripper_open' if opening else 'gripper_close']
        check(self.arm.set_gripper_position(target, wait=False, auto_enable=False), 'gripper target')

    def close(self):
        try:
            if self.arm is not None:
                self.arm.release_report_callback(self._on_report)
                self.arm.disconnect()
        finally:
            self._owner_lock.close()
