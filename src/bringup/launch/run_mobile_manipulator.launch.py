import os

from ament_index_python.packages import get_package_share_directory
from camera_config.loader import default_config_file
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def component(package, filename, enabled=None, **arguments):
    source = os.path.join(get_package_share_directory(package), 'launch', filename)
    return GroupAction(
        scoped=True, condition=IfCondition(LaunchConfiguration(enabled)) if enabled else None,
        actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(source),
                                          launch_arguments=arguments.items())])


def components(context):
    cfg = context.launch_configurations
    mode = cfg['arm_model']
    if 'include_arm' in cfg or 'external_arm_feedback' in cfg:
        if mode != 'auto':
            raise ValueError('Use arm_model alone, not together with include_arm/external_arm_feedback.')
        for key in ('include_arm', 'external_arm_feedback'):
            if key in cfg and cfg[key] not in ('true', 'false'):
                raise ValueError(f'{key} must be true or false')
        if cfg.get('include_arm') == 'false':
            mode = 'hidden'
        elif cfg.get('external_arm_feedback') == 'true':
            mode = 'live'
    fixed = mode == 'auto' and cfg['use_arm'] == 'false'
    return [
        component('mycar_description', 'run_description.launch.py',
                  include_arm='false' if mode == 'hidden' else 'true',
                  use_fixed_arm_pose='true' if fixed else 'false'),
        component('bringup', 'devices/run_chassis.launch.py', 'use_chassis'),
        component('bringup', 'devices/run_mid360.launch.py', 'use_mid360', use_rviz='false'),
        component('bringup', 'devices/run_arm.launch.py', 'use_arm', use_description='false'),
        component('camera_ros2', 'camera.launch.py', 'use_camera',
                  config=LaunchConfiguration('camera_config_file'),
                  show_preview=LaunchConfiguration('show_camera_preview')),
    ]


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value='true', choices=['true', 'false'],
                                description=f'Start the {key[4:]} driver.')
          for key in ('use_chassis', 'use_mid360', 'use_arm', 'use_camera')),
        DeclareLaunchArgument('arm_model', default_value='auto', choices=['auto', 'live', 'hidden'],
                              description='auto: fixed without arm driver, live with it; live: external feedback also allowed.'),
        DeclareLaunchArgument('show_camera_preview', default_value='false', choices=['true', 'false'],
                              description='Open a separate RGB-D preview when the camera is enabled.'),
        DeclareLaunchArgument('camera_config_file', default_value=default_config_file(),
                              description='Shared D435 configuration YAML.'),
        OpaqueFunction(function=components),
    ])
