import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('pointcloud_to_scan')

    params_file = LaunchConfiguration('params_file')
    cloud_topic = LaunchConfiguration('cloud_topic')
    raw_scan_topic = LaunchConfiguration('raw_scan_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    target_frame = LaunchConfiguration('target_frame')
    output_frame = LaunchConfiguration('output_frame')
    use_sim_time = LaunchConfiguration('use_sim_time')

    converter = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[
            params_file,
            {
                'target_frame': target_frame,
                'use_sim_time': use_sim_time,
            },
        ],
        remappings=[
            ('cloud_in', cloud_topic),
            ('scan', raw_scan_topic),
        ],
    )

    reprojector = Node(
        package='pointcloud_to_scan',
        executable='scan_reprojector.py',
        name='scan_reprojector',
        output='screen',
        parameters=[
            params_file,
            {
                'input_scan': raw_scan_topic,
                'output_scan': scan_topic,
                'target_frame': output_frame,
                'use_sim_time': use_sim_time,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                package_share,
                'config',
                'mid360_to_scan.yaml',
            ),
            description='YAML parameters for pointcloud_to_laserscan.',
        ),
        DeclareLaunchArgument(
            'cloud_topic',
            default_value='/livox/lidar',
            description='Input MID360 PointCloud2 topic.',
        ),
        DeclareLaunchArgument(
            'raw_scan_topic',
            default_value='/scan_raw',
            description='Intermediate LaserScan topic in target_frame.',
        ),
        DeclareLaunchArgument(
            'target_frame',
            default_value='livox_level_frame',
            description='Frame used before height filtering.',
        ),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/scan',
            description='Output LaserScan topic reprojected into output_frame.',
        ),
        DeclareLaunchArgument(
            'output_frame',
            default_value='base_footprint',
            description='Frame id for the final LaserScan topic.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true.',
        ),
        converter,
        reprojector,
    ])
