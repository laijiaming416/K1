"""导航：底盘 + 雷达 + 地图 + AMCL + nav2（静态地图定位导航）。

先决：用 mapping.launch.py 建好图并存成 ~/maps/map.yaml。

用法：
    ros2 launch mecanum_nav navigation.launch.py
    ros2 launch mecanum_nav navigation.launch.py map:=$HOME/maps/map.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')

    # 底盘 + 雷达 + 自过滤（C30D 底盘 / C1 雷达）
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('mecanum_nav'),
                                  'launch', 'hardware.launch.py'])),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('nav2_bringup'),
                                  'launch', 'bringup_launch.py'])),
        launch_arguments={
            'slam': 'False',
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'params_file': PathJoinSubstitution(
                [FindPackageShare('mecanum_nav'), 'config', 'nav2_params.yaml']),
            'use_composition': 'False',
            'autostart': 'True',
        }.items())

    mux = Node(
        package='mecanum_teleop', executable='cmd_mux',
        name='cmd_mux', output='screen',
        parameters=[{'nav_topic': '/cmd_vel'}])

    restorer = Node(
        package='mecanum_nav', executable='pose_restorer',
        name='pose_restorer', output='screen',
        parameters=[{'map_file': ParameterValue(map_yaml, value_type=str),
                     'use_sim_time': use_sim_time}])

    web = Node(
        package='mecanum_nav', executable='map_web_view',
        name='map_web_view', output='screen',
        parameters=[{'port': 8080}])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map', default_value='/home/laijinxuan/maps/map.yaml',
                              description='地图 yaml 路径'),
        hardware,
        mux,
        nav2,
        restorer,
        web,
    ])
