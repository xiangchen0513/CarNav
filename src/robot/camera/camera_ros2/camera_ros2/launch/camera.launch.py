from importlib.resources import files
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    ResetLaunchConfigurations,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from camera_config.loader import load_config


def launch_camera(context):
    config_file = LaunchConfiguration('config').perform(context)
    config = load_config(config_file)
    stream, ros = config['stream'], config['ros']
    prefix = '/' + '/'.join((ros['namespace'].strip('/'), ros['name'].strip('/')))
    expected_topics = (prefix + '/color/image_raw',
                       prefix + '/aligned_depth_to_color/image_raw')
    if (ros['color_topic'], ros['depth_topic']) != expected_topics:
        raise ValueError('Configured topics must match the launched camera namespace/name')
    profile = f"{stream['width']}x{stream['height']}x{stream['fps']}"
    driver = Path(get_package_share_directory('realsense2_camera')) / 'launch' / 'rs_launch.py'
    rs_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(driver)),
        launch_arguments={
            'camera_namespace': ros['namespace'],
            'camera_name': ros['name'],
            'rgb_camera.color_profile': profile,
            'depth_module.depth_profile': profile,
            'enable_color': 'true',
            'enable_depth': 'true',
            'enable_sync': 'true',
            'align_depth.enable': 'true',
        }.items(),
    )
    return [
        # rs_launch validates every visible launch configuration. Keep the process
        # environment, but expose only driver arguments inside this group.
        GroupAction(scoped=True, actions=[ResetLaunchConfigurations(), rs_launch]),
        # Preview is optional; exiting it must not stop the driver.
        Node(package='camera_ros2', executable='preview',
             name='camera_preview', output='screen',
             arguments=['--config', config_file],
             condition=IfCondition(LaunchConfiguration('show_preview'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(
            files('camera_config').joinpath('config/d435.yaml')),
            description='Shared D435 configuration'),
        DeclareLaunchArgument('show_preview', default_value='false',
                              description='Open a separate RGB-D preview window'),
        OpaqueFunction(function=launch_camera),
    ])
