"""Ouster driver with this robot's fixed settings, so the command stays short:

    ros2 launch ouster_cluster lidar.launch.py

Any value can still be overridden, e.g. sensor_hostname:=169.254.80.193
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# name: (default, description)
DEFAULTS = {
    # Static IP stored on the sensor (network override), reached through eth0 192.168.194.100.
    'sensor_hostname': ('192.168.194.50', 'sensor IP or hostname'),
    # Stamp clouds/IMU with this computer's clock (chrony) instead of the sensor's internal clock.
    'timestamp_mode': ('TIME_FROM_ROS_TIME', 'TIME_FROM_ROS_TIME or TIME_FROM_INTERNAL_OSC'),
    # step_block_node needs reflectivity (original) and the IMU; images/LaserScan are not used.
    'point_type': ('original', 'point cloud layout'),
    'proc_mask': ('IMU|PCL', 'driver processors to run'),
    'viz': ('false', 'start RViz with the driver'),
    # step_block needs 2048x10; the driver switches the sensor to it if it is in another mode.
    'lidar_mode': ('2048x10', 'lidar mode (empty: keep the sensor setting)'),
}


def generate_launch_description():
    driver = os.path.join(get_package_share_directory('ouster_ros'), 'launch', 'sensor.launch.xml')
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in DEFAULTS.items()] + [
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(driver),
                launch_arguments={k: LaunchConfiguration(k) for k in DEFAULTS}.items(),
            ),
        ])
