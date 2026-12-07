from copy import deepcopy

import pytest
import yaml

from camera_config.loader import load_config


def test_existing_defaults():
    config = load_config()
    assert config['stream'] == dict(width=640, height=480, fps=15,
                                    align_depth_to_color=True)
    assert config['camera']['intrinsics'][0][0] == 610.180
    assert config['camera']['extrinsics_cam2gripper'][2][3] == -0.15833409
    assert config['ros']['depth_topic'].endswith('/aligned_depth_to_color/image_raw')


@pytest.mark.parametrize('section,key,value', [
    ('stream', 'width', 0),
    ('stream', 'fps', True),
    ('stream', 'align_depth_to_color', False),
    ('capture', 'timeout_sec', float('nan')),
    ('preview', 'fps', 0),
    ('preview', 'max_width', 1.5),
    ('preview', 'max_height', True),
    ('preview', 'stale_timeout_sec', float('inf')),
    ('preview', 'depth_max_mm', -1),
    ('ros', 'sync_slop_sec', -1),
    ('ros', 'qos_depth', 0),
    ('ros', 'color_topic', ''),
    ('camera', 'intrinsics', [[1, 2]]),
    ('camera', 'dist_coeffs', [0, 0]),
    ('camera', 'extrinsics_cam2gripper', [[0] * 4] * 4),
])
def test_invalid_config(tmp_path, section, key, value):
    config = deepcopy(load_config())
    config[section][key] = value
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError):
        load_config(path)


def test_legacy_config_gets_preview_defaults(tmp_path):
    config = deepcopy(load_config())
    expected = config.pop('preview')
    path = tmp_path / 'legacy.yaml'
    path.write_text(yaml.safe_dump(config))
    assert load_config(path)['preview'] == expected
