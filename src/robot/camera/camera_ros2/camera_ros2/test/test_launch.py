import importlib.util
from importlib.resources import files
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription

from camera_config.loader import load_config
from camera_ros2.preview import main


@pytest.fixture
def launch_module(monkeypatch):
    path = Path(__file__).resolve().parents[1] / 'launch' / 'camera.launch.py'
    spec = importlib.util.spec_from_file_location('camera_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: '/tmp/driver')
    return module


@pytest.mark.parametrize('preview', ['false', 'true'])
def test_launch_config_and_preview_condition(launch_module, preview):
    context = LaunchContext()
    context.launch_configurations.update(
        config=str(files('camera_config').joinpath('config/d435.yaml')),
        show_preview=preview)
    group, window = launch_module.launch_camera(context)
    driver, = [action for action in group.get_sub_entities()
               if isinstance(action, IncludeLaunchDescription)]
    arguments = dict(driver.launch_arguments)
    assert arguments['rgb_camera.color_profile'] == '640x480x15'
    assert arguments['depth_module.depth_profile'] == '640x480x15'
    assert arguments['align_depth.enable'] == 'true'
    assert window.condition.evaluate(context) == (preview == 'true')
    assert len(launch_module.generate_launch_description().entities) == 3


def test_mismatched_topic_rejected(launch_module, tmp_path):
    config = load_config()
    config['ros']['name'] = 'another_camera'
    path = tmp_path / 'mismatch.yaml'
    path.write_text(yaml.safe_dump(config))
    context = LaunchContext()
    context.launch_configurations['config'] = str(path)
    with pytest.raises(ValueError, match='topics must match'):
        launch_module.launch_camera(context)


def test_preview_without_display(monkeypatch):
    monkeypatch.delenv('DISPLAY', raising=False)
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    assert main(['--ros-args', '-r', '__node:=test_preview']) == 1
