"""Start the robot and persistent voice stack; mode_manager owns pickup lifecycle."""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _include(package, file_name, arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch',
                                  file_name])),
        launch_arguments=(arguments or {}).items())


def generate_launch_description():
    start_mode = LaunchConfiguration('start_mode')
    map_name = LaunchConfiguration('map_name')
    map_yaml = LaunchConfiguration('map')
    rviz = LaunchConfiguration('rviz')

    robot = _include('mecanum_nav', 'robot.launch.py', {
        'start_mode': start_mode,
        'map_name': map_name,
        'map': map_yaml,
        'web': 'true',
        'rviz': rviz,
    })

    def _setup():
        # launch 不允许复用同一个 action 实例，两个时间点各建一个
        return ExecuteProcess(
            cmd=['bash', PathJoinSubstitution(
                [FindPackageShare('jetarm_bringup'), 'scripts',
                 'setup_system.sh'])],
            output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('start_mode', default_value='mapping',
                              description='mapping 或 navigation'),
        DeclareLaunchArgument('map_name', default_value='room7'),
        DeclareLaunchArgument('map', default_value='/home/laijinxuan/maps/room7.yaml'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('voice_chat_port', default_value='18094'),
        DeclareLaunchArgument('voice_audio_device', default_value='plughw:CARD=Device,DEV=0'),
        robot,
        _include('jetarm_bringup', 'voice.launch.py', {
            'managed_chat': 'true',
            'chat_port': LaunchConfiguration('voice_chat_port'),
            'mode_managed': 'true',
            'audio_device': LaunchConfiguration('voice_audio_device'),
        }),
        TimerAction(period=5.0, actions=[_setup()]),
        TimerAction(period=30.0, actions=[_setup()]),
    ])