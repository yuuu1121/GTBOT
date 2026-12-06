"""Everything for the lidar view in one command: Ouster driver, step-block detector, web view.

    ros2 launch gtbot_web all.launch.py            # then open http://<robot ip>:8080/
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(package, name, arguments=None):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=(arguments or {}).items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8080', description='HTTP port of the web view'),
        _include('ouster_cluster', 'lidar.launch.py'),
        # agent_imu false: no IMU reports the target's rotation here; true makes yaw trail a turning target by ~0.9 s.
        _include('ouster_cluster', 'step_block.launch.py', {'agent_imu': 'false'}),
        _include('gtbot_web', 'web.launch.py', {'port': LaunchConfiguration('port')}),
    ])
