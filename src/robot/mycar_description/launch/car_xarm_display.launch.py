import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
        description="Absolute path to the car + xArm xacro file.",
    )
    rviz_config = DeclareLaunchArgument(
        name="rviz_config",
        default_value=default_rviz_config,
        description="Absolute path to the RViz config file.",
    )
    arm_xyz = DeclareLaunchArgument(
        name="arm_xyz",
        default_value="0 0 0",
        description="xArm base xyz relative to base_link.",
    )
    arm_rpy = DeclareLaunchArgument(
        name="arm_rpy",
        default_value="0 0 0",
        description="xArm base rpy relative to base_link.",
    )
    use_joint_state_publisher = DeclareLaunchArgument(
        name="use_joint_state_publisher",
        default_value="true",
        description="Publish default xArm joint states for model display.",
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(mycar_description, "launch", "run_description.launch.py")),
        launch_arguments={"include_arm": "true",
                          "use_fixed_arm_pose": LaunchConfiguration("use_joint_state_publisher")}.items(),
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        output="screen",
    )

    return LaunchDescription([
        model,
        rviz_config,
        arm_xyz,
        arm_rpy,
        use_joint_state_publisher,
        robot_state_publisher,
        rviz2,
    ])
