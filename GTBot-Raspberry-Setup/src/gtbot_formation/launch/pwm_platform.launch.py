"""실물 메인 수상선 기동 — 지각(ouster_cluster + platform_perception) + 편대 제어(koopman_formation).

LiDAR 드라이버와 수상선 자체 구동(heading_hold.launch.py: IMU + cascade + pwm + 텔레옵)은
여기서 띄우지 않는다. 먼저 따로 띄워 /ouster/points 와 IMU 토픽이 나오는 상태에서 실행한다.

사용: ros2 launch gtbot_formation pwm_platform.launch.py
      imu_topic:=/imu/data_filtered   플랫폼 yaw 를 읽을 Imu 토픽(기본 = heading_hold 의 madgwick 출력)
      perception:=false               지각을 따로 띄운 경우

코드 안의 로봇 이름(gtbot, gtbot2, gtbot3)은 리맵으로 agent1~3 에 잇는다 — 노드 코드는 그대로다.
에이전트 초기 배치는 platform_perception 의 SPAWN_REL(플랫폼 기준 (1.5,0), (-0.75,±1.3) m)을
따라야 트랙이 agent1·2·3 순서로 붙는다.
메인 수상선·에이전트 전부 같은 ROS_DOMAIN_ID 여야 토픽이 이어진다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

AGENTS = {'gtbot': 'agent1', 'gtbot2': 'agent2', 'gtbot3': 'agent3'}


def generate_launch_description():
    pkg = get_package_share_directory('gtbot_formation')
    remaps = [SetRemap('/platform/imu', LaunchConfiguration('imu_topic'))]
    for old, new in AGENTS.items():
        for t in ('state_est', 'accel_cmd'):
            remaps.append(SetRemap(f'/{old}/{t}', f'/{new}/{t}'))
    return LaunchDescription([
        # 시뮬용 SHM 전용 DDS 프로파일이 export된 셸이면 기기 간 통신이 끊긴다(hardware_platform.launch.py 주석).
        UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data_filtered'),
        DeclareLaunchArgument('perception', default_value='true'),
        GroupAction(remaps + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg, 'launch', 'perception.launch.py')),
                condition=IfCondition(LaunchConfiguration('perception'))),
            # 파라미터는 hardware_platform.launch.py 와 같다(실기: odometry 없음).
            Node(package='gtbot_formation', executable='koopman_formation', output='screen',
                 parameters=[{'state_source': 'lidar', 'excite_div': 16.0,
                              'warmup_steps': 200, 'require_odom': False}]),
        ]),
    ])
