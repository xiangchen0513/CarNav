from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def publish_model(context):
    model = LaunchConfiguration('model').perform(context)
    mappings = {key: LaunchConfiguration(key).perform(context)
                for key in ('include_arm', 'arm_xyz', 'arm_rpy')}
    xml = xacro.process_file(model, mappings=mappings).toxml()
    fixed = (mappings['include_arm'] == 'true' and
             LaunchConfiguration('use_fixed_arm_pose').perform(context) == 'true')
    remappings = [('joint_states', 'arm_display/joint_states')] if fixed else []
    pose_nodes = []
    if fixed:
        config = Path(get_package_share_directory('mycar_description')) / 'config/arm_display_pose.yaml'
        pose_nodes.append(Node(package='joint_state_publisher', executable='joint_state_publisher',
                               name='arm_display_pose', parameters=[str(config)], remappings=remappings))
    return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 remappings=remappings,
                 parameters=[{'robot_description': ParameterValue(xml, value_type=str)}],
                 output='screen'), *pose_nodes]


def generate_launch_description():
    model = Path(get_package_share_directory('mycar_description')) / 'urdf/car.urdf.xacro'
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value=str(model)),
        DeclareLaunchArgument('include_arm', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_fixed_arm_pose', default_value='false', choices=['true', 'false'],
                              description='Render the configured pose instead of consuming live joint states.'),
        DeclareLaunchArgument('arm_xyz', default_value='0 0 0',
                              description='Existing effective arm mount relative to base_link, meters'),
        DeclareLaunchArgument('arm_rpy', default_value='0 0 0'),
        OpaqueFunction(function=publish_model),
    ])
