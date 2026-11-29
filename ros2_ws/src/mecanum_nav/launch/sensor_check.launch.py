"""传感器自检：底盘 + C1 雷达 + 车体线稿 + RViz。

用法：
    ros2 launch mecanum_nav sensor_check.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('mecanum_nav'),
                                  'launch', 'hardware.launch.py'])),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    outline = Node(
        package='c30d_viz', executable='car_outline',
        name='car_outline', output='screen')

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', PathJoinSubstitution(
            [FindPackageShare('mecanum_nav'), 'config', 'sensor_check.rviz'])],
        additional_env={'QT_QPA_PLATFORM': 'xcb'})

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        hardware,
        outline,
        rviz,
    ])