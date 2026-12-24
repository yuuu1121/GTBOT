"""stellarHD 카메라 퍼블리셔 + 노출 시각표."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('stellarhd_cam'), 'config', 'camera_params.yaml')
    return LaunchDescription([
        Node(
            package='stellarhd_cam',
            executable='camera_node',
            name='stellarhd_camera',
            parameters=[params],
            output='screen',
        ),
    ])
