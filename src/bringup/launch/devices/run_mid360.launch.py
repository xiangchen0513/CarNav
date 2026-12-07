from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_lidar(context):
    for key, value in {'xfer_format': '0', 'multi_topic': '0', 'frame_id': 'livox_frame'}.items():
        if context.launch_configurations.get(key, value) != value:
            raise ValueError(f'{key} is fixed at {value} for the installed model and /scan pipeline.')
    driver = Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
                  name='livox_lidar_publisher', output='screen', parameters=[{
                      'xfer_format': 0, 'multi_topic': 0, 'data_src': 0, 'output_data_type': 0,
                      'publish_freq': ParameterValue(LaunchConfiguration('publish_freq'), value_type=float),
                      'frame_id': 'livox_frame', 'user_config_path': LaunchConfiguration('mid360_config_file'),
                      'cmdline_input_bd_code': 'livox0000000001', 'lvx_file_path': '/tmp/livox_test.lvx',
                  }])
    converter = Path(get_package_share_directory('pointcloud_to_scan')) / 'launch/mid360_to_scan.launch.py'
    # In particular, do not forward Nav2's params_file to the converter.
    scan = GroupAction(forwarding=False,
                       launch_configurations={'use_sim_time': LaunchConfiguration('use_sim_time', default='false')},
                       actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(converter)))])
    display = Path(get_package_share_directory('livox_ros_driver2')) / 'config/display_point_cloud_ROS2.rviz'
    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                condition=IfCondition(LaunchConfiguration('use_rviz')),
                arguments=['--display-config', LaunchConfiguration('rviz_config', default=str(display))])
    return [driver, scan, rviz]


def generate_launch_description():
    config = Path(get_package_share_directory('livox_ros_driver2')) / 'config/MID360_config.json'
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false'],
                              description='Open a standalone point cloud window.'),
        DeclareLaunchArgument('publish_freq', default_value='10.0', description='Point cloud frequency (Hz).'),
        DeclareLaunchArgument('mid360_config_file', default_value=LaunchConfiguration(
            'user_config_path', default=str(config)), description='Livox network/device JSON (default: MID360_config.json).'),
        OpaqueFunction(function=start_lidar),
    ])
