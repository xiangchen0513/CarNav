from arm_control.motion_guard import limit


# Planar subset of teleop_twist_keyboard. t/b vertical motion is not a chassis DOF.
BINDINGS = {
    'i': (1, 0, 0), 'u': (1, 0, 1), 'o': (1, 0, -1),
    'j': (0, 0, 1), 'l': (0, 0, -1), ',': (-1, 0, 0),
    '.': (-1, 0, 1), 'm': (-1, 0, -1),
    'I': (1, 0, 0), 'U': (1, 1, 0), 'O': (1, -1, 0),
    'J': (0, 1, 0), 'L': (0, -1, 0), '<': (-1, 0, 0),
    '>': (-1, -1, 0), 'M': (-1, 1, 0),
}
SPEED_KEYS = {'q': (1.1, 1.1), 'z': (0.9, 0.9), 'w': (1.1, 1),
              'x': (0.9, 1), 'e': (1, 1.1), 'c': (1, 0.9)}


def planar_velocity(held, linear, angular):
    requested = [sum(BINDINGS[key][i] for key in held if key in BINDINGS) for i in range(3)]
    xy = limit(requested[:2], 1.0)
    return [v * linear for v in xy] + [max(-1, min(1, requested[2])) * angular]


class BaseInput:
    def __init__(self):
        self.linear_scale = self.angular_scale = 1.0

    def change_speed(self, key):
        linear, angular = SPEED_KEYS[key]
        self.linear_scale = max(0.05, min(1.0, self.linear_scale * linear))
        self.angular_scale = max(0.05, min(1.0, self.angular_scale * angular))

    def velocity(self, held, limits):
        return planar_velocity(held, self.linear_scale * limits['base_linear_speed_m_s'],
                               self.angular_scale * limits['base_angular_speed_rad_s'])
