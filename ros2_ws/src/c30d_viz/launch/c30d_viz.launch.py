"""车体线稿：单独启动，配合 RViz 的 Marker 显示（topic /car_outline）。"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='c30d_viz',
            executable='car_outline',
            name='car_outline',
            output='screen'),
        Node(
            package='c30d_viz',
            executable='scan_filter',
            name='scan_filter',
            output='screen',
            parameters=[{'mask_radius_m': 0.20,
                         'lidar_x_m': 0.025,
                         'lidar_y_m': 0.0}]),
    ])
