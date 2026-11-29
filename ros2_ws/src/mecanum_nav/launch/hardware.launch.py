"""底盘硬件：C30D 底盘 + C1 雷达 + 车体自过滤（robot/navigation/mapping 共用）。

原来分三处各写一遍 marcum_base / jy901p_imu / d2_lidar 的节点定义，
换成 C30D 后统一收在这里，三个 launch 只需要 include 这一个文件。

链路：
    /dev/ttyACM0 460800 (USART3 -> CH9102F)  ->  c30d_base
      /odom 50 Hz   /imu/data_raw 100 Hz   /battery_state 2 Hz
      /battery_voltage（Float32，兼容旧网页面板）

    /dev/ttyUSB0 460800 (CP2102N)            ->  rplidar_node
      /scan 10 Hz, frame=laser_link

    /scan -> scan_filter（挖掉车心 0.20 m）-> /scan_filtered
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    port = LaunchConfiguration('port')
    lidar_port = LaunchConfiguration('lidar_port')

    base = Node(
        package='c30d_base', executable='base_node',
        name='c30d_base', output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'port': port}])

    # 官方 rplidar_ros + 静态 TF base_link -> laser_link (0.025, 0, 0.115)
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('c1_lidar'),
                                  'launch', 'c1_lidar.launch.py'])),
        launch_arguments={'port': lidar_port}.items())

    # 车体自过滤：车心 0.20 m 圆柱盲区，否则雷达会看到自己的车
    scan_filter = Node(
        package='c30d_viz', executable='scan_filter',
        name='scan_filter', output='screen',
        parameters=[{'mask_radius_m': 0.20,
                     'lidar_x_m': 0.025,
                     'use_sim_time': use_sim_time}])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0',
                              description='C30D 底盘串口（USART3 -> CH9102F）'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0',
                              description='C1 雷达串口（CP2102N）'),
        base,
        lidar,
        scan_filter,
    ])