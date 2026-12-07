from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    speed = LaunchConfiguration('speed')
    turn = LaunchConfiguration('turn')
    repeat_rate = LaunchConfiguration('repeat_rate')
    key_timeout = LaunchConfiguration('key_timeout')

    teleop = ExecuteProcess(
        cmd=[
            'ros2',
            'run',
            'bringup',
            'teleop_keyboard',
            '--ros-args',
            '-p',
            ['speed:=', speed],
            '-p',
            ['turn:=', turn],
            '-p',
            ['repeat_rate:=', repeat_rate],
            '-p',
            ['key_timeout:=', key_timeout],
        ],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'speed',
            default_value='0.3',
            description='Default linear speed in m/s',
        ),
        DeclareLaunchArgument(
            'turn',
            default_value='0.4',
            description='Default angular speed in rad/s',
        ),
        DeclareLaunchArgument(
            'repeat_rate',
            default_value='30.0',
            description='Held-key command repeat rate in Hz',
        ),
        DeclareLaunchArgument(
            'key_timeout',
            default_value='0.2',
            description='Seconds without keyboard input before teleop publishes zero',
        ),
        teleop,
    ])
