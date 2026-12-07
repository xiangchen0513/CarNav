import os

from ament_index_python.packages import get_package_share_directory
from arm_control.configuration import default_config_file
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def select_driver(context):
    driver = LaunchConfiguration('arm_driver').perform(context)
    if driver == 'legacy':
        if LaunchConfiguration('arm_mock').perform(context).lower() == 'true':
            raise ValueError('arm_mock is unavailable with legacy driver')
        return [Node(
            package='xarm_control', executable='xarm_ros_node', output='screen',
            parameters=[{'auto_home': False}],
        )]
    if driver != 'new':
        raise ValueError('arm_driver must be new or legacy')
    return [Node(
        package='arm_control', executable='control_node', output='screen',
        parameters=[{
            'config_file': LaunchConfiguration('arm_config_file'),
            'mock': ParameterValue(LaunchConfiguration('arm_mock'), value_type=bool),
            'allow_motion': ParameterValue(LaunchConfiguration('arm_allow_motion'), value_type=bool),
        }],
    )]


def start_arm(context):
    actions = select_driver(context)
    if LaunchConfiguration('use_description').perform(context) == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('mycar_description'), 'launch', 'run_description.launch.py')),
            launch_arguments={'include_arm': 'true', 'use_fixed_arm_pose': 'false'}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_description', default_value=LaunchConfiguration('load_description', default='false'),
                              choices=['true', 'false'], description='Also publish the robot model (standalone; default false).'),
        DeclareLaunchArgument('arm_driver', default_value='new', choices=['new', 'legacy'],
                              description='Use legacy only for tasks that need the old driver API.'),
        DeclareLaunchArgument('arm_config_file', default_value=default_config_file(),
                              description='Configuration YAML for the new arm driver.'),
        DeclareLaunchArgument('arm_mock', default_value='false', choices=['true', 'false'],
                              description='Test the new driver without connecting to hardware.'),
        DeclareLaunchArgument('arm_allow_motion', default_value='false', choices=['true', 'false'],
                              description='Explicit permission after TCP/load and workspace verification'),
        OpaqueFunction(function=start_arm),
    ])
