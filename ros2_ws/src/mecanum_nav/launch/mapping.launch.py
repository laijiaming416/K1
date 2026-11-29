"""建图：底盘 + 雷达 + slam_toolbox（mapping 异步模式）。

用法：
    ros2 launch mecanum_nav mapping.launch.py
    ros2 launch mecanum_nav mapping.launch.py rviz:=true
    ros2 launch mecanum_nav mapping.launch.py rviz:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    map_name = LaunchConfiguration('map_name')

    # 底盘 + 雷达 + 自过滤（C30D 底盘 / C1 雷达）
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('mecanum_nav'),
                                  'launch', 'hardware.launch.py'])),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    outline = Node(
        package='c30d_viz', executable='car_outline',
        name='car_outline', output='screen')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('slam_toolbox'),
                                  'launch', 'online_async_launch.py'])),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': PathJoinSubstitution(
                [FindPackageShare('mecanum_nav'), 'config', 'slam_params.yaml']),
        }.items())

    web = Node(
        package='mecanum_nav', executable='map_web_view',
        name='map_web_view', output='screen',
        parameters=[{'port': 8080}])

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', PathJoinSubstitution(
            [FindPackageShare('mecanum_nav'), 'config', 'mapping.rviz'])],
        # 板子的桌面是 labwc + Xwayland，Qt 默认走 wayland 会让 OGRE 建 GLX 窗口失败，
        # 这里强制 rviz2 用 xcb 后端。
        additional_env={'QT_QPA_PLATFORM': 'xcb'},
        condition=IfCondition(rviz))

    mux = Node(
        package='mecanum_teleop', executable='cmd_mux',
        name='cmd_mux', output='screen')

    restorer = Node(
        package='mecanum_nav', executable='pose_restorer',
        name='pose_restorer', output='screen',
        parameters=[{'map_file': ParameterValue(map_name, value_type=str),
                     'use_sim_time': use_sim_time,
                     'publish_initial': False,
                     'global_fallback': False,
                     'check_amcl': False,
                     'amcl_wait': 0.0}])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='是否在开发板显示器上打开 RViz2'),
        DeclareLaunchArgument('map_name', default_value='map',
                              description='与保存地图时用的名字一致，用于记录末位姿'),
        hardware,
        mux,
        outline,
        slam,
        web,
        rviz_node,
        restorer,
    ])
