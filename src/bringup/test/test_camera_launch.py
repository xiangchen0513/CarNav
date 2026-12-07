import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription

from camera_config.loader import default_config_file


def test_camera_defaults_disable_and_forwarding(monkeypatch):
    name = 'run_mobile_manipulator'
    path = Path(__file__).resolve().parents[1] / 'launch' / f'{name}.launch.py'
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda pkg: f'/tmp/{pkg}')
    sources = []
    original = module.PythonLaunchDescriptionSource

    def source(path):
        sources.append(path)
        return original(path)

    monkeypatch.setattr(module, 'PythonLaunchDescriptionSource', source)
    description = module.generate_launch_description()
    context = LaunchContext()
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    assert context.launch_configurations['use_camera'] == 'true'
    assert context.launch_configurations['show_camera_preview'] == 'false'
    assert context.launch_configurations['camera_config_file'] == default_config_file()
    group = module.components(context)[-1]
    assert group.condition.evaluate(context)
    context.launch_configurations['use_camera'] = 'false'
    assert not group.condition.evaluate(context)
    context.launch_configurations.update(camera_config_file='/tmp/other.yaml',
                                         show_camera_preview='true')
    include, = [entity for entity in group.get_sub_entities()
                if isinstance(entity, IncludeLaunchDescription)]
    arguments = dict(include.launch_arguments)
    assert arguments['config'].perform(context) == '/tmp/other.yaml'
    assert arguments['show_preview'].perform(context) == 'true'
    assert sources.count('/tmp/camera_ros2/launch/camera.launch.py') == 1
