import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument


def module():
    path = Path(__file__).resolve().parents[1] / 'launch' / 'devices' / 'run_arm.launch.py'
    spec = importlib.util.spec_from_file_location('arm_launch', path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def test_new_driver_read_only_defaults_and_legacy_selection():
    launch = module()
    context = LaunchContext()
    for entity in launch.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    assert context.launch_configurations['arm_driver'] == 'new'
    assert context.launch_configurations['arm_allow_motion'] == 'false'
    assert context.launch_configurations['arm_mock'] == 'false'
    assert len(launch.select_driver(context)) == 1
    context.launch_configurations['arm_driver'] = 'legacy'
    assert len(launch.select_driver(context)) == 1
    context.launch_configurations['arm_mock'] = 'true'
    with pytest.raises(ValueError, match='unavailable'):
        launch.select_driver(context)
