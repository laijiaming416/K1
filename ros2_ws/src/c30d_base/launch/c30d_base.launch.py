"""启动 C30D 底盘节点。

用法：
    ros2 launch c30d_base c30d_base.launch.py
    ros2 launch c30d_base c30d_base.launch.py port:=/dev/ttyACM0

不下发速度时车不动；/cmd_vel_final 超过 250 ms 没有新指令即发零速。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='auto',
                              description='串口设备，auto 自动探测'),
        Node(
            package='c30d_base',
            executable='base_node',
            name='c30d_base',
            output='screen',
            parameters=[{
                'port': port,
                'baud': 460800,
                'max_linear': 0.40,
                'max_angular': 0.80,
                'cmd_rate_hz': 50.0,
                'watchdog_ms': 250.0,
                'publish_tf': True,
            }]),
    ])
