import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('bringup')
    carto_mapping_share = get_package_share_directory('carto_mapping')

    basic_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'run_mobile_manipulator.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('start_basic')),
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    configuration_directory = LaunchConfiguration('configuration_directory')
    configuration_basename = LaunchConfiguration('configuration_basename')
    imu_topic = LaunchConfiguration('imu_topic')
    imu_min_acc_norm = LaunchConfiguration('imu_min_acc_norm')
    resolution = LaunchConfiguration('resolution')
    publish_period_sec = LaunchConfiguration('publish_period_sec')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    imu_gate = Node(
        package='carto_mapping',
        executable='imu_gate',
        output='screen',
        parameters=[{
            'input_topic': '/imu/data',
            'output_topic': imu_topic,
            'min_acc_norm': imu_min_acc_norm,
        }],
    )

    mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(carto_mapping_share, 'launch', 'mapping.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'configuration_directory': configuration_directory,
            'configuration_basename': configuration_basename,
            'imu_topic': imu_topic,
            'resolution': resolution,
            'publish_period_sec': publish_period_sec,
            'use_rviz': use_rviz,
            'rviz_config': rviz_config,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('start_basic', default_value='true', choices=['true', 'false'],
                              description='Start robot hardware and model; disable if already running.'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'configuration_directory',
            default_value=os.path.join(carto_mapping_share, 'config'),
            description='Full path to Cartographer config directory',
        ),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='carto_2d_mapping.lua',
            description='Cartographer 2D mapping lua file',
        ),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='/imu/data_cartographer',
            description='Filtered IMU topic used by Cartographer',
        ),
        DeclareLaunchArgument(
            'imu_min_acc_norm',
            default_value='0.1',
            description='Minimum valid IMU acceleration norm',
        ),
        DeclareLaunchArgument(
            'resolution',
            default_value='0.05',
            description='Resolution of a grid cell in the published occupancy grid',
        ),
        DeclareLaunchArgument(
            'publish_period_sec',
            default_value='1.0',
            description='OccupancyGrid publishing period',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz if true',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(bringup_share, 'rviz', 'mapping.rviz'),
            description='Full path to Cartographer mapping RViz config',
        ),
        basic_launch,
        imu_gate,
        mapping_launch,
    ])
