"""视觉抓取启动（需要先启动 arm_node 与 camera_node）。

用法：
    ros2 launch jetarm_grasp grasp.launch.py
    ros2 launch jetarm_grasp grasp.launch.py model_path:=/path/to/block.onnx
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    min_area = LaunchConfiguration('min_area')
    height = LaunchConfiguration('height_mm')

    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value=EnvironmentVariable(
            'JETARM_GRASP_MODEL', default_value='/home/laijinxuan/ros2_ws/models/pickup-block-480.onnx')),
        DeclareLaunchArgument('model_class_count', default_value='1'),
        DeclareLaunchArgument('model_class_id', default_value='0'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('execute_pick', default_value='false'),
        DeclareLaunchArgument('smooth_photo_motion', default_value='true'),
        DeclareLaunchArgument('z_try_mm', default_value='30.0'),
        DeclareLaunchArgument('min_grasp_z_mm', default_value='0.0'),
        DeclareLaunchArgument('min_area', default_value='8000.0'),
        DeclareLaunchArgument('height_mm', default_value='70.0'),
        Node(
            package='jetarm_grasp',
            executable='grasp_node',
            name='grasp_node',
            output='screen',
            parameters=[{
                'model_path': ParameterValue(LaunchConfiguration('model_path'), value_type=str),
                'model_class_count': ParameterValue(
                    LaunchConfiguration('model_class_count'), value_type=int),
                'model_class_id': ParameterValue(
                    LaunchConfiguration('model_class_id'), value_type=int),
                'enable_motion': ParameterValue(
                    LaunchConfiguration('enable_motion'), value_type=bool),
                'execute_pick': ParameterValue(
                    LaunchConfiguration('execute_pick'), value_type=bool),
                'smooth_photo_motion': ParameterValue(
                    LaunchConfiguration('smooth_photo_motion'), value_type=bool),
                'z_try_mm': ParameterValue(
                    LaunchConfiguration('z_try_mm'), value_type=float),
                'min_grasp_z_mm': ParameterValue(
                    LaunchConfiguration('min_grasp_z_mm'), value_type=float),
                'min_area': ParameterValue(min_area, value_type=float),
                'height_mm': ParameterValue(height, value_type=float),
            }],
        ),
    ])