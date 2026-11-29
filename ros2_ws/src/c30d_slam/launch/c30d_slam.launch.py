"""C30D 建图：slam_toolbox 在线异步模式。

订阅 /scan_filtered（已去掉车体回波），发布 /map 与 TF map->odom。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('c30d_slam'),
                          'config', 'slam_params.yaml')
    return LaunchDescription([
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params]),
    ])
