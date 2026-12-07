from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_chassis(context):
    tuning = {'serial_port', 'baudrate', 'send_period', 'cmd_timeout', 'vxy_deadzone', 'wz_deadzone'}
    obsolete = tuning.intersection(context.launch_configurations)
    if obsolete:
        raise ValueError(f'Move {sorted(obsolete)} into chassis_config_file (ROS parameter YAML).')
    path = Path(LaunchConfiguration('chassis_config_file').perform(context)).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f'Chassis configuration not found: {path}')
    return [Node(package='serial_to_stm_py', executable='serial_node', name='serial_node',
                 output='screen', parameters=[str(path)])]


def generate_launch_description():
    config = Path(get_package_share_directory('serial_to_stm_py')) / 'config/chassis.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('use_imu', default_value='true', choices=['true', 'false'],
                              description='Start the chassis WIT IMU.'),
        DeclareLaunchArgument('chassis_config_file', default_value=str(config),
                              description='Serial port, timing, watchdog and dead zones.'),
        OpaqueFunction(function=start_chassis),
        Node(package='wit_ros2_imu', executable='wit_ros2_imu', output='screen',
             condition=IfCondition(LaunchConfiguration('use_imu'))),
    ])
