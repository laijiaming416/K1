"""手动驾驶：启动 C30D 底盘节点 + 手柄遥控节点。

用法：
    ros2 launch mecanum_teleop joy_drive.launch.py
    ros2 launch mecanum_teleop joy_drive.launch.py port:=/dev/ttyACM0

启动后按手柄 START 使能（底盘蜂鸣器响 1 声），摇杆控制底盘；
再次按 START 停止（响 2 声）。左肩减速、右肩加速。

蜂鸣器走底盘串口（/buzz -> 固件 CMD_BUZZ），不再占用 /dev/ttyUSB*。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')

    base = Node(
        package='c30d_base', executable='base_node',
        name='c30d_base', output='screen',
        parameters=[{'port': port}])

    joy = Node(
        package='mecanum_teleop', executable='joy_teleop',
        name='joy_teleop', output='screen',
        parameters=[{'buzzer_port': ''}])

    mux = Node(
        package='mecanum_teleop', executable='cmd_mux',
        name='cmd_mux', output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0',
                              description='C30D 底盘串口（USART3 -> CH9102F）'),
        base,
        joy,
        mux,
    ])