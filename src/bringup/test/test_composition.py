"""Walk the real launch composition without executing nodes or opening hardware."""
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import perform_substitutions
from launch_ros.actions import Node


def walk(context, entity, nodes, includes, stop_at):
    if entity.condition and not entity.condition.evaluate(context):
        return
    if isinstance(entity, IncludeLaunchDescription):
        entity.launch_description_source.get_launch_description(context)
        filename = Path(entity.launch_description_source.location).name
        includes.append(filename)
        if filename in stop_at:
            return
    if isinstance(entity, Node):
        nodes.append((entity.node_package, dict(context.launch_configurations)))
        return
    if isinstance(entity, (ExecuteProcess, RegisterEventHandler)):
        return
    for child in entity.execute(context) or ():
        if hasattr(child, 'entities'):
            for action in child.entities:
                walk(context, action, nodes, includes, stop_at)
        else:
            walk(context, child, nodes, includes, stop_at)


def inspect(name, **settings):
    context = LaunchContext()
    context.launch_configurations.update(settings)
    path = Path(get_package_share_directory('bringup')) / 'launch' / name
    ld = PythonLaunchDescriptionSource(str(path)).get_launch_description(context)
    nodes, includes = [], []
    for action in ld.entities:
        walk(context, action, nodes, includes, {'mapping.launch.py'})
    return nodes, includes


def test_composition_and_scopes():
    nodes, includes = inspect('run_mobile_manipulator.launch.py', use_rviz='true',
                              load_description='true', params_file='nav2-only.yaml')
    packages = [name for name, _ in nodes]
    for name in ('robot_state_publisher', 'wit_ros2_imu', 'serial_to_stm_py',
                 'arm_control', 'livox_ros_driver2', 'pointcloud_to_laserscan', 'pointcloud_to_scan'):
        assert packages.count(name) == 1
    assert 'rviz2' not in packages and 'joint_state_publisher' not in packages
    assert includes.count('rs_launch.py') == 1
    scan = next(cfg for name, cfg in nodes if name == 'pointcloud_to_laserscan')
    assert scan['params_file'].endswith('/mid360_to_scan.yaml')
    nodes, includes = inspect('run_mobile_manipulator.launch.py', use_arm='false', use_mid360='false',
                              use_imu='false', use_camera='false')
    assert [name for name, _ in nodes] == [
        'robot_state_publisher', 'joint_state_publisher', 'serial_to_stm_py']


@pytest.mark.parametrize('settings,include_arm,fixed', [
    ({'arm_model': 'auto'}, 'true', True), ({'arm_model': 'live'}, 'true', False),
    ({'arm_model': 'hidden'}, 'false', False),
    ({'external_arm_feedback': 'true'}, 'true', False), ({'include_arm': 'false'}, 'false', False)])
def test_display_without_arm_driver(settings, include_arm, fixed):
    nodes, _ = inspect('run_mobile_manipulator.launch.py', use_arm='false', use_camera='false',
                       **settings)
    packages = [name for name, _ in nodes]
    assert packages.count('joint_state_publisher') == int(fixed)
    assert packages.count('robot_state_publisher') == 1
    assert next(cfg for name, cfg in nodes if name == 'robot_state_publisher')['include_arm'] == include_arm
    assert 'arm_control' not in packages and 'xarm_control' not in packages


@pytest.mark.parametrize('preview', ['true', 'false'])
def test_camera_driver_scope(preview, capsys):
    nodes, _ = inspect('run_mobile_manipulator.launch.py', use_arm='false',
                       show_camera_preview=preview)
    packages = [pkg for pkg, _ in nodes]
    assert 'arm_control' not in packages and 'xarm_control' not in packages
    assert packages.count('camera_ros2') == int(preview == 'true')
    driver, = [cfg for pkg, cfg in nodes if pkg == 'realsense2_camera']
    assert 'use_arm' not in driver and 'show_preview' not in driver and 'config' not in driver
    assert 'is not supported' not in capsys.readouterr().out


@pytest.mark.parametrize('name', ['run_nav.launch.py', 'run_slam.launch.py'])
def test_algorithm_only(name):
    nodes, includes = inspect(name, start_basic='false')
    assert nodes and 'run_mobile_manipulator.launch.py' not in includes


@pytest.mark.parametrize('entry,layout', [('run_slam', 'mapping.rviz'), ('run_nav', 'navigation.rviz')])
def test_default_rviz_layout(entry, layout):
    share = Path(get_package_share_directory('bringup'))
    context = LaunchContext()
    ld = PythonLaunchDescriptionSource(str(share / 'launch' / (entry + '.launch.py'))).get_launch_description(context)
    defaults = {arg.name: perform_substitutions(context, arg.default_value)
                for arg in ld.get_launch_arguments() if arg.name in ('use_rviz', 'rviz_config')}
    assert defaults == {'use_rviz': 'true', 'rviz_config': str(share / 'rviz' / layout)}
    assert yaml.safe_load(Path(defaults['rviz_config']).read_text())['Visualization Manager']['Displays']


@pytest.mark.parametrize('argument', ['xfer_format', 'multi_topic'])
def test_incompatible_lidar_settings_rejected(argument):
    with pytest.raises(ValueError, match=argument):
        inspect('devices/run_mid360.launch.py', **{argument: '1'})


def test_old_chassis_watchdog_is_not_silently_ignored():
    with pytest.raises(ValueError, match='cmd_timeout'):
        inspect('devices/run_chassis.launch.py', cmd_timeout='0.1')


def test_installed_chassis_defaults():
    nodes, _ = inspect('devices/run_chassis.launch.py', use_imu='false')
    (name, cfg), = nodes
    assert name == 'serial_to_stm_py'
    settings = yaml.safe_load(Path(cfg['chassis_config_file']).read_text())
    assert settings['serial_node']['ros__parameters'] == {
        'serial_port': '/dev/chassis_stm32', 'baudrate': 115200, 'send_period': 0.02,
        'cmd_timeout': 0.25, 'vxy_deadzone': 0.0, 'wz_deadzone': 0.0}


@pytest.mark.parametrize('entry,arguments', [
    ('devices/run_arm', 'use_description arm_driver arm_config_file arm_mock arm_allow_motion'),
    ('devices/run_chassis', 'use_imu chassis_config_file'),
    ('devices/run_mid360', 'use_rviz publish_freq mid360_config_file'),
    ('run_mobile_manipulator', 'use_chassis use_mid360 use_arm use_camera arm_model show_camera_preview camera_config_file'),
])
def test_public_arguments(entry, arguments):
    path = Path(get_package_share_directory('bringup')) / 'launch' / (entry + '.launch.py')
    description = PythonLaunchDescriptionSource(str(path)).get_launch_description(LaunchContext())
    assert {arg.name for arg in description.get_launch_arguments()} == set(arguments.split())


def test_arm_parameter_forwarding_and_conflicts():
    nodes, _ = inspect('run_mobile_manipulator.launch.py', arm_mock='true',
                       arm_allow_motion='true', use_description='true')
    arm = next(cfg for name, cfg in nodes if name == 'arm_control')
    assert (arm['arm_mock'], arm['arm_allow_motion'], arm['use_description']) == ('true', 'true', 'false')
    with pytest.raises(ValueError, match='arm_model'):
        inspect('run_mobile_manipulator.launch.py', arm_model='hidden', include_arm='true')


def test_both_models_preserve_sensor_transforms():
    model = Path(get_package_share_directory('mycar_description')) / 'urdf/car.urdf.xacro'
    for include_arm in ('true', 'false'):
        robot = ET.fromstring(xacro.process_file(str(model), mappings={'include_arm': include_arm}).toxml())
        for joint, parent, child, xyz, rpy in (
            ('base_fix', 'base_footprint', 'base_link', '0.0 0.0 0.075564', '0 0 0'),
            ('livox_joint', 'base_link', 'livox_frame', '0.278 0.0 0.163', '0 0.3490658504 0'),
            ('livox_level_joint', 'base_link', 'livox_level_frame', '0.278 0.0 0.163', '0 0 0'),
            ('imu_joint', 'base_link', 'imu_link', '0.274 0 0.004436', '0 0 0'),
        ):
            j = robot.find(f"joint[@name='{joint}']")
            assert j.get('type') == 'fixed'
            assert (j.find('parent').get('link'), j.find('child').get('link')) == (parent, child)
            assert (j.find('origin').get('xyz'), j.find('origin').get('rpy')) == (xyz, rpy)
        mount = next(
            (j for j in robot.findall('joint') if j.find('child').get('link') == 'xarm_link_base'), None)
        assert (mount is not None) == (include_arm == 'true')
        if mount is not None:
            assert mount.find('parent').get('link') == 'base_link'
            assert mount.find('origin').get('xyz') == '0 0 0'
