from importlib.resources import files
from pathlib import Path

import numpy as np
import yaml


def default_config_file():
    return str(files('camera_config').joinpath('config/d435.yaml'))


def load_config(path=None):
    source = Path(path or default_config_file()).expanduser()
    with source.open('r', encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError('camera configuration must be a mapping')
    camera = config['camera']
    for key, shape in [('intrinsics', (3, 3)), ('extrinsics_cam2gripper', (4, 4))]:
        value = np.asarray(camera[key], dtype=float)
        if value.shape != shape or not np.isfinite(value).all():
            raise ValueError(f'invalid {key}: expected finite {shape}')
    intrinsics = np.asarray(camera['intrinsics'])
    if intrinsics[0, 0] <= 0 or intrinsics[1, 1] <= 0:
        raise ValueError('focal lengths must be positive')
    if not np.allclose(camera['extrinsics_cam2gripper'][3], [0, 0, 0, 1]):
        raise ValueError('invalid homogeneous transform last row')
    distortion = np.asarray(camera['dist_coeffs'], dtype=float)
    if distortion.size != 5 or not np.isfinite(distortion).all():
        raise ValueError('expected five finite distortion coefficients')
    for key in ('width', 'height', 'fps'):
        value = config['stream'][key]
        if type(value) is not int or value <= 0:
            raise ValueError(f'stream.{key} must be a positive integer')
    if config['stream']['align_depth_to_color'] is not True:
        raise ValueError('these RGB-D consumers require depth aligned to color')
    for section, key in [('capture', 'timeout_sec'), ('ros', 'sync_slop_sec')]:
        value = float(config[section][key])
        if not np.isfinite(value) or value <= 0:
            raise ValueError(f'{section}.{key} must be finite and positive')
    for key in ('qos_depth', 'sync_queue_size'):
        if type(config['ros'][key]) is not int or config['ros'][key] <= 0:
            raise ValueError(f'ros.{key} must be a positive integer')
    for key in ('namespace', 'name', 'color_topic', 'depth_topic'):
        if not isinstance(config['ros'][key], str) or not config['ros'][key].strip():
            raise ValueError(f'ros.{key} must be a nonempty string')
    # Compatibility for existing calibration files without display settings.
    preview = config.setdefault('preview', {})
    if not isinstance(preview, dict):
        raise ValueError('preview must be a mapping')
    for key, default in dict(fps=5, max_width=320, max_height=240,
                             stale_timeout_sec=1.0, depth_max_mm=2000).items():
        preview.setdefault(key, default)
        value = preview[key]
        if type(value) not in (int, float) or not np.isfinite(value) or value <= 0:
            raise ValueError(f'preview.{key} must be finite and positive')
    for key in ('max_width', 'max_height'):
        if type(preview[key]) is not int:
            raise ValueError(f'preview.{key} must be an integer')
    return config
