"""실물 에이전트(gtbot 1대, PCA9685 PWM) 기동 — 시뮬과 같은 velocity_loop + PWM 어댑터.

  hwt9053 + madgwick ─ /<robot>/imu/data_filtered ─▶ velocity_loop ◀─ /<robot>/accel_cmd·state_est (메인 수상선)
                                                         │ /<robot>/thrusters (4ch setpoint, 시뮬 규약)
                                                         ▼
                              thruster_bridge ─cmd_vel─▶ cascade_controller(헤딩 유지 OFF)
                                                         │ thruster_pwm_cmd
                                                         ▼
                                                      pwm_node ─▶ PCA9685 ─▶ ESC

사용: ros2 launch gtbot_formation pwm_agent.launch.py robot:=agent1
      use_pwm:=false  pwm_node 없이 드라이런(모터 안 돎, /<robot>/thruster_pwm_cmd 만 확인)
      use_imu:=true   IMU 도 여기서 띄움 (기본 false: imu-madgwick.service 가 이미 띄움.
                      켜기 전에 systemctl --user stop imu-madgwick — /dev/imu 중복 점유 방지)

heading_hold.launch.py 와 동시에 띄우지 말 것 — 둘 다 thruster_pwm_cmd 를 낸다.
제어 이득은 hardware_robot.launch.py(시뮬 게이트 통과 구성)와 같다. 실기 캘리브레이션 항목:
  thruster_bridge axis_gain(축 부호·크기), velocity_loop kpsi·imu_yaw_sign.
메인 수상선·에이전트 전부 같은 ROS_DOMAIN_ID 여야 토픽이 이어진다.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _params(pkg, fname, node):
    # 노드 이름 키 yaml 을 dict 로 읽어 넘긴다 — 네임스페이스를 씌워도 그대로 적용된다.
    path = os.path.join(get_package_share_directory(pkg), 'config', fname)
    with open(path) as f:
        return yaml.safe_load(f)[node]['ros__parameters']


# 편대 구동 출력 제한. 이 런치에만 적용 — config yaml 과 heading_hold 는 그대로.
MAX_CMD = 0.25       # 채널 하드 리밋 (기존 설정과 동일)
XY_MAX = 0.15        # 병진 한계 (기존 설정과 동일)
AXIS_GAIN = [0.6, -0.6, 1.0]   # 기본값 [0.3, -0.3, 1.0] 에서 병진만 2배, 요 그대로
YAW_CMD_MAX = 0.03   # 회전 한계 (velocity_loop 가 실제 쓰는 최대 0.06 의 절반)


def generate_launch_description():
    robot = LaunchConfiguration('robot')
    use_pwm = IfCondition(LaunchConfiguration('use_pwm'))
    use_imu = IfCondition(LaunchConfiguration('use_imu'))
    return LaunchDescription([
        # 시뮬용 SHM 전용 DDS 프로파일이 export된 셸이면 기기 간 통신이 끊긴다(hardware_robot.launch.py 주석).
        UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE'),
        DeclareLaunchArgument('robot', default_value='agent1'),
        DeclareLaunchArgument('use_pwm', default_value='true'),
        DeclareLaunchArgument('use_imu', default_value='false'),
        # IMU 는 기존 hwt9053 런치를 그대로 쓴다 -> /<robot>/imu/data_raw, data_filtered
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('hwt9053_driver'),
                'launch', 'hwt9053_madgwick.launch.py')),
            launch_arguments={'namespace': robot, 'use_rviz': 'false',
                              'use_mag': 'false'}.items(),
            condition=use_imu),
        Node(package='thruster_pwm_control', executable='pwm_node', name='pwm_node',
             namespace=robot, output='screen', condition=use_pwm,
             parameters=[_params('thruster_pwm_control', 'thruster_pwm_params.yaml', 'pwm_node'),
                         {'max_cmd': MAX_CMD}]),
        Node(package='thruster_pwm_control', executable='cascade_controller_node',
             name='cascade_controller', namespace=robot, output='screen',
             parameters=[_params('thruster_pwm_control', 'heading_hold_params.yaml',
                                 'cascade_controller'),
                         # 헤딩은 velocity_loop 가 잡는다: 유지 OFF, angular.z 가 곧 N.
                         {'hold_enabled': False, 'manual_yaw_gain': 1.0,
                          'max_cmd': MAX_CMD, 'xy_max': XY_MAX,
                          'yaw_cmd_max': YAW_CMD_MAX}]),
        Node(package='thruster_pwm_control', executable='thruster_bridge',
             name='thruster_bridge', namespace=robot, output='screen',
             # cascade_controller 와 같은 X/Y 한계를 준다.
             parameters=[{'xy_max': XY_MAX,
                          # 지령 -> 추력 배율 [전진, 횡(우현->좌측이라 음수), 요]. 기본 [0.3, -0.3, 1.0] 의 병진 2배.
                          'axis_gain': AXIS_GAIN}]),
        Node(package='gtbot_formation', executable='velocity_loop', output='screen',
             parameters=[{'robot': robot, 'heading_mode': 'bearing',
                          'yaw_source': 'imu', 'odom_source': 'est',
                          'v_max': 0.2, 'kv': 1.0, 'kpsi': 0.18,
                          'e_deadband': 0.03, 'k_yaw_off': 0.005,
                          'vref_tau': 0.5, 'imu_yaw_sign': -1.0}],
             remappings=[(['/', robot, '/imu'], ['/', robot, '/imu/data_filtered'])]),
    ])
