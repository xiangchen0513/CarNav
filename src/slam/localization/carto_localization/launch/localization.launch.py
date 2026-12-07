import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('carto_localization')
    default_config_dir = os.path.join(package_share, 'config')

    use_sim_time = LaunchConfiguration('use_sim_time')
    configuration_directory = LaunchConfiguration('configuration_directory')
    configuration_basename = LaunchConfiguration('configuration_basename')
    pbstream = LaunchConfiguration('pbstream')
    odom_frame = LaunchConfiguration('odom_frame')
    base_frame = LaunchConfiguration('base_frame')

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', configuration_directory,
            '-configuration_basename', configuration_basename,
            '-load_state_filename', pbstream,
        ],
        remappings=[
            ('/imu', '/imu/data'),
        ],
    )

    odom_bridge = Node(
        package='carto_localization',
        executable='cartographer_odom_bridge',
        name='cartographer_odom_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_frame': odom_frame,
            'base_frame': base_frame,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'configuration_directory',
            default_value=default_config_dir,
            description='Full path to Cartographer config directory',
        ),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='carto_2d_localization.lua',
            description='Cartographer localization lua file',
        ),
        DeclareLaunchArgument(
            'pbstream',
            default_value='',
            description='Full path to Cartographer pbstream file',
        ),
        DeclareLaunchArgument(
            'odom_frame',
            default_value='odom',
            description='Odometry frame used by the bridge',
        ),
        DeclareLaunchArgument(
            'base_frame',
            default_value='base_footprint',
            description='Robot base frame used by the bridge',
        ),
        cartographer_node,
        odom_bridge,
    ])
