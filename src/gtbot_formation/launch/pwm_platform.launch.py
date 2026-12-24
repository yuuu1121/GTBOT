"""실물 메인 수상선 기동 — 지각(ouster_cluster + platform_perception) + 편대 제어(koopman_formation).

LiDAR 드라이버와 수상선 자체 구동(heading_hold.launch.py: IMU + cascade + pwm + 텔레옵)은
여기서 띄우지 않는다. 먼저 따로 띄워 /ouster/points 와 IMU 토픽이 나오는 상태에서 실행한다.

사용: ros2 launch gtbot_formation pwm_platform.launch.py
      imu_topic:=/imu/data_filtered   플랫폼 IMU yaw 기준으로 바꿀 때. 기본(/unused)은 LiDAR 고정 기준:
                                      agent1 자리 = os_lidar -x 쪽 radius(기본 1.5 m)(웹 화면에선 빨간 x축 쪽),
                                      수상선이 돌면 자리도 같이 돈다.
      lidar_yaw_bias:=0.0             자리 전체를 180° 돌릴 때(기본 π: target1 이 웹 빨간 x축 쪽)
      soft_radius:=0.0                자리 근처 지령 완화를 끌 때(기본 0.5 m: 자리에서 휘청거림 억제, koopman_node 주석)
      solo:=false                     3대 운용. 기본(true)은 실물 1대 시험: 스텝블록 A1 = agent1, agent2·3 은 자리에 선 가상 로봇
      real_agents:=12                 실물 2대(agent1·2), agent3 은 가상. 실물 번호를 이어 쓰며 지정하면 solo 보다 우선
      step_yaw_offset_2:=1.5708       agent2 만 스텝블록 yaw 에 더하는 장착 각 [rad]. agent1·3 은 그대로
      step_meas_max_age:=1.0          검출기 실측이 1 s 넘게 끊기면 예측 위치를 버리고 로봇을 세운다(기본 0 = 끔)
      input_mode:=boxes               반사판 상자 검출로 되돌릴 때. 기본(step)은 /step_block/agent_N/pose_kf (웹의 A1~A3)
      radius:=0.866                   목표 자리 반경(기본 1.5 m). 값을 바꾼 첫 기동에 모델 재적합 약 4분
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
                            SetEnvironmentVariable, UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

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
        DeclareLaunchArgument('imu_topic', default_value='/unused'),
        # 자리 반경(라이다 원점에서 각 target 까지, m). relative_state 가 환경변수로 읽는다 — 시뮬 런치는 0.866 유지.
        DeclareLaunchArgument('radius', default_value='1.5'),
        SetEnvironmentVariable('GTBOT_FORMATION_RADIUS', LaunchConfiguration('radius')),
        DeclareLaunchArgument('perception', default_value='true'),
        # 실물 로봇은 스텝블록 표적을 달고 있다(반사판 상자는 주변 반사체와 섞인다). 지금은 1대 시험이 기본.
        DeclareLaunchArgument('input_mode', default_value='step'),
        DeclareLaunchArgument('solo', default_value='true'),
        DeclareLaunchArgument('soft_radius', default_value='0.5'),
        # target1 = os_lidar -x 쪽 radius = 웹(base_link) 빨간 x축 쪽. 0 이면 그 반대편.
        DeclareLaunchArgument('lidar_yaw_bias', default_value='3.14159265'),
        GroupAction(remaps + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg, 'launch', 'perception.launch.py')),
                condition=IfCondition(LaunchConfiguration('perception'))),
            # 파라미터는 hardware_platform.launch.py 와 같다(실기: odometry 없음).
            Node(package='gtbot_formation', executable='koopman_formation', output='screen',
                 parameters=[{'state_source': 'lidar', 'excite_div': 16.0,
                              'warmup_steps': 200, 'require_odom': False,
                              'soft_radius': ParameterValue(LaunchConfiguration('soft_radius'), value_type=float)}]),
        ]),
    ])
