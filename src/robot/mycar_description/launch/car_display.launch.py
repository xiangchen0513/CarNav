import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mycar_description = get_package_share_directory("mycar_description")
    default_model_path = os.path.join(mycar_description, "urdf", "car.urdf.xacro")
    default_rviz_config = os.path.join(mycar_description, "rviz", "car_display.rviz")

    model = DeclareLaunchArgument(
        name="model",
        default_value=default_model_path,
        description="Absolute path to the robot URDF file.",
    )
    rviz_config = DeclareLaunchArgument(
        name="rviz_config",
        default_value=default_rviz_config,
        description="Absolute path to the RViz config file.",
    )
    use_rviz = DeclareLaunchArgument(
        name="use_rviz",
        default_value="false",
        description="Launch RViz with the robot display config.",
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(mycar_description, "launch", "run_description.launch.py")),
        launch_arguments={"include_arm": "false"}.items(),
    )

    rviz2 = Node(
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        package="rviz2",
        executable="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        output="screen",
    )

    return LaunchDescription([
        model,
        rviz_config,
        use_rviz,
        robot_state_publisher,
        rviz2,
    ])
