"""Start pickup hardware and task nodes for navigation mode."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _include(package, file_name, *, condition=None, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch',
                                  file_name])),
        launch_arguments=arguments.items(), condition=condition)


def generate_launch_description():
    motion = EnvironmentVariable('JETARM_GRASP_ENABLE_MOTION', default_value='true')
    return LaunchDescription([
        _include('jetarm_arm', 'arm.launch.py', condition=IfCondition(motion)),
        _include('jetarm_camera', 'camera.launch.py'),
        _include(
            'jetarm_grasp', 'grasp.launch.py',
            enable_motion=motion,
            execute_pick=EnvironmentVariable('JETARM_GRASP_ENABLE_PICK', default_value='true'),
            smooth_photo_motion=EnvironmentVariable('JETARM_GRASP_SMOOTH_PHOTO', default_value='true'),
            z_try_mm=EnvironmentVariable('JETARM_GRASP_Z_TRY_MM', default_value='30.0'),
            min_grasp_z_mm=EnvironmentVariable('JETARM_GRASP_MIN_Z_MM', default_value='0.0')),
        _include(
            'jetarm_mission', 'mission.launch.py', condition=IfCondition(motion),
            enable_grasp_recovery=EnvironmentVariable(
                'JETARM_GRASP_ENABLE_RECOVERY', default_value='false')),
    ])
