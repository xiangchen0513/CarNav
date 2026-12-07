# 启动链路：
# 基础节点启动 -> 等 /scan 和 /imu/data -> 启动 Cartographer -> 等 TF 稳定 -> 启动 Nav2
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    ExecuteProcess,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.substitutions import PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('bringup')
    carto_localization_share = get_package_share_directory(
        'carto_localization'
    )
    carto_navigation_share = get_package_share_directory(
        'carto_navigation'
    )

    # 第一个launch文件，启动basic节点
    basic_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_share,
                'launch',
                'run_mobile_manipulator.launch.py',
            )
        ),
        condition=IfCondition(LaunchConfiguration('start_basic')),
    )

    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_name = LaunchConfiguration('map_name')
    pbstream = LaunchConfiguration('pbstream')
    configuration_directory = LaunchConfiguration('configuration_directory')
    configuration_basename = LaunchConfiguration('configuration_basename')
    odom_frame = LaunchConfiguration('odom_frame')
    base_frame = LaunchConfiguration('base_frame')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    use_rviz = LaunchConfiguration('use_rviz')
    record_debug = LaunchConfiguration('record_debug')
    debug_bag_prefix = LaunchConfiguration('debug_bag_prefix')
    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM',
        '1',
    )
    default_debug_bag_prefix = os.path.join(
        str(Path.home()),
        'CarNav',
        'debug_bags',
        'run_nav_debug',
    )

    default_config_dir = os.path.join(carto_localization_share, 'config')
    default_map = PathJoinSubstitution([
        carto_navigation_share,
        'map',
        PythonExpression(["'map_' + '", map_name, "' + '.yaml'"]),
    ])
    default_pbstream = PathJoinSubstitution([
        carto_navigation_share,
        'map',
        PythonExpression(["'map_' + '", map_name, "' + '.pbstream'"]),
    ])
    default_params = os.path.join(
        carto_navigation_share,
        'config',
        'nav2_params.yaml',
    )

    # 启动第一个basic节点后，检查传感器信息是否到位，否则阻塞在此
    def make_input_check_node():
        return Node(
            package='bringup',
            executable='wait_for_nav_inputs.py',
            name='nav_input_readiness_probe',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'use_sim_time': use_sim_time,
                'scan_topic': '/scan',
                'imu_topic': '/imu/data',
                'scan_min_messages': 3,
                'imu_min_messages': 10,
                'check_period_sec': 1.0,
                'timeout_sec': 30.0,
            }],
        )

    # 启动第二个定位节点后，检查tf是否到位，否则阻塞在此
    def make_tf_check_node():
        return Node(
            package='bringup',
            executable='wait_for_nav_tf.py',
            name='nav_tf_readiness_probe',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'use_sim_time': use_sim_time,
                'map_frame': 'map',
                'odom_frame': 'odom',
                'base_frame': 'base_footprint',
                'odom_topic': '/odom',
                'scan_topic': '/scan',
                'check_period_sec': 1.0,
                'timeout_sec': 30.0,
                'stable_checks': 3,
            }],
        )

    # 第二个launch文件，启动定位节点
    def make_localization_launch():
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    carto_localization_share,
                    'launch',
                    'localization.launch.py',
                )
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'pbstream': pbstream,
                'configuration_directory': configuration_directory,
                'configuration_basename': configuration_basename,
                'odom_frame': odom_frame,
                'base_frame': base_frame,
            }.items(),
        )

    # 第三个launch文件，启动导航节点
    def make_nav_launch():
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    carto_navigation_share,
                    'launch',
                    'nav.launch.py',
                )
            ),
            launch_arguments={
                'namespace': namespace,
                'use_namespace': use_namespace,
                'use_sim_time': use_sim_time,
                'map': map_yaml,
                'params_file': params_file,
                'autostart': autostart,
                'use_composition': use_composition,
                'use_respawn': use_respawn,
                'log_level': log_level,
                'use_rviz': use_rviz,
                'rviz_config': LaunchConfiguration('rviz_config'),
            }.items(),
        )

    debug_bag_recording = ExecuteProcess(
        condition=IfCondition(record_debug),
        cmd=[
            'ros2',
            'bag',
            'record',
            '--include-hidden-topics',
            '-o',
            debug_bag_prefix,
            '/tf',
            '/tf_static',
            '/scan',
            '/imu/data',
            '/odom',
            '/cmd_vel',
            '/map',
            '/rosout',
            '/plan',
            '/local_plan',
            '/global_plan',
            '/local_costmap/costmap',
            '/local_costmap/costmap_raw',
            '/local_costmap/costmap_updates',
            '/local_costmap/published_footprint',
            '/global_costmap/costmap',
            '/global_costmap/costmap_raw',
            '/global_costmap/costmap_updates',
            '/global_costmap/published_footprint',
            '/navigate_to_pose/_action/feedback',
            '/navigate_to_pose/_action/status',
            '/navigate_to_pose/_action/result',
            '/navigate_through_poses/_action/feedback',
            '/navigate_through_poses/_action/status',
            '/navigate_through_poses/_action/result',
            '/planner_server/transition_event',
            '/controller_server/transition_event',
            '/bt_navigator/transition_event',
        ],
        output='screen',
    )

    def on_input_check_exit(event, context):
        if event.returncode == 0:
            tf_check_node = make_tf_check_node()
            tf_check_exit_handler = RegisterEventHandler(
                OnProcessExit(
                    target_action=tf_check_node,
                    on_exit=on_tf_check_exit,
                )
            )
            return [
                LogInfo(
                    msg='[run_nav] 传感器输入已稳定，开始启动定位。'
                ),
                make_localization_launch(),
                tf_check_exit_handler,
                tf_check_node,
            ]

        return [
            LogInfo(
                msg=(
                    f'[run_nav][ERROR] 传感器输入检查失败，导航未启动。'
                    f' 检查程序退出码: {event.returncode}'
                )
            ),
            LogInfo(
                msg=(
                    '[run_nav][ERROR] 请优先检查 /scan、/imu/data、雷达、IMU '
                    '以及串口节点。'
                )
            ),
            EmitEvent(
                event=Shutdown(
                    reason='Sensor readiness probe failed',
                )
            ),
        ]

    def on_tf_check_exit(event, context):
        if event.returncode == 0:
            return [
                LogInfo(
                    msg='[run_nav] 前置检查通过，开始启动导航栈。'
                ),
                make_nav_launch(),
            ]

        return [
            LogInfo(
                msg=(
                    f'[run_nav][ERROR] 前置检查失败，导航未启动。'
                    f' 检查程序退出码: {event.returncode}'
                )
            ),
            LogInfo(
                msg=(
                    '[run_nav][ERROR] 请优先查看 TF、/odom、/scan 以及 Cartographer '
                    '相关日志。'
                )
            ),
            EmitEvent(
                event=Shutdown(
                    reason='TF readiness probe failed',
                )
            ),
        ]

    # 启动basic节点后，检查的总入口
    input_check_node = make_input_check_node()
    input_check_exit_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=input_check_node,
            on_exit=on_input_check_exit,
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('start_basic', default_value='true', choices=['true', 'false'],
                              description='Start robot hardware and model; disable if already running.'),
        stdout_linebuf_envvar,
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Top-level namespace',
        ),
        DeclareLaunchArgument(
            'use_namespace',
            default_value='false',
            description='Whether to apply a namespace to the navigation stack',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='lab612',
            description='Map name without the map_ prefix',
        ),
        DeclareLaunchArgument(
            'pbstream',
            default_value=default_pbstream,
            description=(
                'Full path to Cartographer pbstream file, derived from '
                'map_name by default'
            ),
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
            'odom_frame',
            default_value='odom',
            description='Odometry frame used by Cartographer',
        ),
        DeclareLaunchArgument(
            'base_frame',
            default_value='base_footprint',
            description='Robot base frame used by Cartographer',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description=(
                'Full path to map yaml file, derived from map_name by '
                'default'
            ),
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to Nav2 params file',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically startup the nav2 stack',
        ),
        DeclareLaunchArgument(
            'use_composition',
            default_value='False',
            description='Whether to use composed bringup',
        ),
        DeclareLaunchArgument(
            'use_respawn',
            default_value='False',
            description='Whether to respawn if a node crashes',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='log level',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz with the navigation layout',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(bringup_share, 'rviz', 'navigation.rviz'),
            description='Full path to navigation RViz config',
        ),
        DeclareLaunchArgument(
            'record_debug',
            default_value='false',
            description='Record a debug rosbag if true',
        ),
        DeclareLaunchArgument(
            'debug_bag_prefix',
            default_value=default_debug_bag_prefix,
            description='Rosbag output prefix when record_debug is true',
        ),
        debug_bag_recording,
        basic_launch,
        LogInfo(
            msg=(
                '[run_nav] 开始等待雷达与 IMU 稳定出流。'
            )
        ),
        input_check_exit_handler,
        input_check_node,
    ])
