import math
from importlib.resources import files
from pathlib import Path

import yaml


def default_config_file():
    return str(files('arm_control').joinpath('config/arm_control.yaml'))


def checked_gripper_speed(config, speed):
    maximum = config['gripper_speed']
    if type(speed) is not int or not 1 <= speed <= maximum:
        raise ValueError(f'gripper speed must be an integer in [1, {maximum}]')
    return speed


def load_config(path=None):
    with Path(path or default_config_file()).expanduser().open() as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError('arm configuration must be a mapping')
    config.setdefault('enable_timeout_sec', 3.0)
    if type(config['allow_motion']) is not bool or not config['xarm_ip']:
        raise ValueError('invalid allow_motion or xarm_ip')
    for key in ('linear_speed_m_s', 'angular_speed_rad_s', 'base_linear_speed_m_s',
                'base_angular_speed_rad_s', 'command_timeout_sec', 'controller_duration_sec',
                'feedback_timeout_sec', 'stationary_time_sec', 'control_rate_hz', 'enable_timeout_sec'):
        value = config[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{key} must be numeric')
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'{key} must be finite and positive')
    if not 1 / config['control_rate_hz'] < config['controller_duration_sec'] <= config['command_timeout_sec']:
        raise ValueError('require period < controller duration <= command timeout')
    for key in ('gripper_open', 'gripper_close'):
        if type(config[key]) is not int or not 0 <= config[key] <= 850:
            raise ValueError(f'{key} must be an integer in [0, 850]')
    if type(config['gripper_speed']) is not int or not 1 <= config['gripper_speed'] <= 5000:
        raise ValueError('gripper_speed must be in [1, 5000]')
    checked_gripper_speed(config, config.setdefault('gripper_default_speed', config['gripper_speed']))
    low, high = config['workspace_min_m'], config['workspace_max_m']
    if low or high:
        if len(low) != 3 or len(high) != 3:
            raise ValueError('workspace bounds require three components')
        if any(not math.isfinite(a) or not math.isfinite(b) or a >= b for a, b in zip(low, high)):
            raise ValueError('invalid workspace bounds')
    return config
