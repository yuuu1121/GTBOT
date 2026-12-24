"""Web view only: the cloud thinning node and the web server.

    ros2 launch gtbot_web web.launch.py            # then open http://<robot ip>:8080/
    ros2 launch gtbot_web web.launch.py port:=9000

The lidar driver and step_block_node are started from the page (buttons), from their own
terminals, or all together with all.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    return [
        Node(
            package='gtbot_web', executable='cloud_overview_node', name='cloud_overview_node', output='screen',
            parameters=[{
                'input_topic': '/ouster/points',
                'output_topic': '/ouster/overview',
                'rate_hz': 2.0,        # the surroundings change slowly; the pose itself goes out at 10 Hz (was 5.0 until 2026-12-23)
                'col_stride': 4,       # of 2048 columns
                'row_stride': 2,       # of 128 rings
                'voxel': 0.20,         # [m] one point per cell
                'min_range': 0.3,
                'max_range': float(LaunchConfiguration('overview_range').perform(context)),
                'z_min': -5.0,
                'z_max': 1.7,          # [m] above the lidar. Here the ceiling is at 1.9-2.1 m (measured 2026-12-03): 2.0 let half of it through
                'max_points': 8000,
            }],
        ),
        Node(
            package='gtbot_web', executable='web_server.py', name='gtbot_web', output='screen',
            # The server exits when the page is closed; take the rest of this launch down with it.
            on_exit=Shutdown(reason='web server exited'),
            parameters=[{'port': int(LaunchConfiguration('port').perform(context)), 'address': '0.0.0.0',
                         'viewer_timeout_s': float(LaunchConfiguration('viewer_timeout').perform(context))}],
        ),
    ]


def generate_launch_description():
    # Point clouds between the nodes on this machine go through shared memory. With the default
    # (UDP loopback) about half of the 12 MB scans are lost and the detector sees gaps up to 1 s.
    # Set here so it also reaches the driver and detector the web server starts, whatever the
    # terminal exported; a profile the user exported themselves is kept.
    shm_profile = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE') or os.path.join(
        get_package_share_directory('gtbot_web'), 'config', 'fastdds_shm.xml')
    return LaunchDescription([
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', shm_profile),
        DeclareLaunchArgument('port', default_value='8080', description='HTTP port of the web view'),
        DeclareLaunchArgument('overview_range', default_value='30.0', description='how far the terrain overview reaches [m]'),
        DeclareLaunchArgument('viewer_timeout', default_value='3.0',
                              description='shut everything down this many seconds after the last browser left (0: never)'),
        OpaqueFunction(function=_nodes),
    ])
