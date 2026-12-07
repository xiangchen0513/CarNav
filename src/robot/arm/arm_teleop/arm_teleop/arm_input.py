from arm_control.motion_guard import limit
import math

from .base_input import BaseInput, BINDINGS, SPEED_KEYS


KEYPAD = {
    'KP_8': 'n8', 'KP_Up': 'n8', 'KP_2': 'n2', 'KP_Down': 'n2',
    'KP_4': 'n4', 'KP_Left': 'n4', 'KP_6': 'n6', 'KP_Right': 'n6',
    'KP_9': 'n9', 'KP_Prior': 'n9', 'KP_3': 'n3', 'KP_Next': 'n3',
    'KP_5': 'n5', 'KP_Begin': 'n5', 'KP_0': 'n0', 'KP_Insert': 'n0',
    'KP_Decimal': 'ndot', 'KP_Delete': 'ndot',
}
ARM_KEYS = {'n8', 'n2', 'n4', 'n6', 'n9', 'n3'}
DEFAULT_TCP_PERCENT = 50


def normalize_key(keysym):
    if keysym in KEYPAD:
        return KEYPAD[keysym]
    return {'comma': ',', 'period': '.', 'less': '<', 'greater': '>', 'S': 's'}.get(keysym, keysym)


class ArmInput:
    """Shared key-state model for arm-only and mobile-arm windows."""

    def __init__(self, mobile=False):
        self.mobile = mobile
        self.mode = 'XYZ'
        self.pressed = set()
        self.active = set()
        self.base = BaseInput()
        self.arm_scale = DEFAULT_TCP_PERCENT / 100

    def set_arm_scale(self, scale):
        if type(scale) not in (int, float) or not math.isfinite(scale) or not .1 <= scale <= 1.0:
            raise ValueError('Arm speed scale must be in [0.1, 1.0]')
        self.arm_scale = scale

    def press(self, key):
        if key in self.pressed:
            return None
        self.pressed.add(key)
        if key == 'space':
            self.cancel()
            return 'stop'
        if key == 'Escape':
            self.cancel()
            return 'quit'
        if key == 's':
            self.active.difference_update(ARM_KEYS)
            self.mode = 'RPY' if self.mode == 'XYZ' else 'XYZ'
        elif key == 'n5':
            return 'clear_error'
        elif key in ('n0', 'ndot'):
            return 'close' if key == 'n0' else 'open'
        elif key in ARM_KEYS or (self.mobile and key in BINDINGS):
            self.active.add(key)
        elif self.mobile and key in ('k', 'K'):
            self.active.difference_update(BINDINGS)
        elif self.mobile and key in SPEED_KEYS:
            self.base.change_speed(key)
        return None

    def release(self, key):
        self.pressed.discard(key)
        self.active.discard(key)

    def cancel(self):
        # Keep physical pressed state: autorepeat cannot restart a stopped direction.
        self.active.clear()

    def velocity(self, limits):
        h = self.active
        if self.mode == 'XYZ':
            direction = [int('n8' in h)-int('n2' in h), int('n4' in h)-int('n6' in h),
                         int('n9' in h)-int('n3' in h)]
            arm = [v * limits['linear_speed_m_s'] for v in limit(direction, 1)] + [0.0] * 3
        else:
            direction = [int('n9' in h)-int('n3' in h), int('n8' in h)-int('n2' in h),
                         int('n4' in h)-int('n6' in h)]
            arm = [0.0] * 3 + [v * limits['angular_speed_rad_s'] for v in limit(direction, 1)]
        base = self.base.velocity(h, limits) if self.mobile else [0.0] * 3
        return [value * self.arm_scale for value in arm], base
