from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _include(package, file_name, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare(package), 'launch', file_name,
        ])),
        launch_arguments=arguments.items(),
    )


def generate_launch_description():
    runtime = EnvironmentVariable(
        'VOICE_RVV_RUNTIME_DIR', default_value='/home/laijinxuan/k1-rvv-voice-20261128.hEGCu0')
    port = LaunchConfiguration('chat_port')
    return LaunchDescription([
        DeclareLaunchArgument('chat_port', default_value='0'),
        DeclareLaunchArgument('managed_chat', default_value='false'),
        DeclareLaunchArgument('mode_managed', default_value='false'),
        ExecuteProcess(
            name='voice_llama_server',
            condition=IfCondition(LaunchConfiguration('managed_chat')),
            cmd=['taskset', '-c', '0-3',
                 PathJoinSubstitution([runtime, 'build-OFF', 'bin', 'llama-server']),
                 '-m', str(Path.home() / 'local-llm-VipZIN/Qwen2.5-0.5B-Instruct-Q4_0.gguf'),
                 '--host', '127.0.0.1', '--port', port, '--alias', 'candidate-qwen',
                 '-t', '4', '-tb', '4', '-c', '1024', '-np', '1', '--no-webui'],
            additional_env={'LD_LIBRARY_PATH': [
                PathJoinSubstitution([runtime, 'runtime-ON']), ':',
                PathJoinSubstitution([runtime, 'build-OFF', 'bin']),
            ]},
            output='log',
        ),
        DeclareLaunchArgument('tts_dir', default_value='/home/laijinxuan/ros2_ws/voice-assets/tts'),
        DeclareLaunchArgument('audio_device', default_value='plughw:CARD=Device,DEV=0'),
        _include('jetarm_asr', 'asr.launch.py'),
        _include('jetarm_tts', 'tts.launch.py', tts_dir=LaunchConfiguration('tts_dir'),
                 audio_device=LaunchConfiguration('audio_device')),
        _include('jetarm_dialog', 'dialog.launch.py', chat_port=port,
                 mode_managed=LaunchConfiguration('mode_managed')),
    ])
