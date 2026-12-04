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
      use_imu:=false  IMU 드라이버를 이미 따로 띄운 경우

heading_hold.launch.py 와 동시에 띄우지 말 것 — 둘 다 thruster_pwm_cmd 를 낸다.
제어 이득은 hardware_robot.launch.py(시뮬 게이트 통과 구성)와 같다. 실기 캘리브레이션 항목:
  thruster_bridge axis_gain(축 부호·크기), velocity_loop kpsi·imu_yaw_sign.
메인 수상선·에이전트 전부 같은 ROS_DOMAIN_ID 여야 토픽이 이어진다.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, UnsetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _params(pkg, fname, node):
    # 노드 이름 키 yaml 을 dict 로 읽어 넘긴다 — 네임스페이스를 씌워도 그대로 적용된다.
    path = os.path.join(get_package_share_directory(pkg), 'config', fname)
    with open(path) as f:
        return yaml.safe_load(f)[node]['ros__parameters']


def generate_launch_description():
    robot = LaunchConfiguration('robot')
    use_pwm = IfCondition(LaunchConfiguration('use_pwm'))
    use_imu = IfCondition(LaunchConfiguration('use_imu'))
    return LaunchDescription([
        # 시뮬용 SHM 전용 DDS 프로파일이 export된 셸이면 기기 간 통신이 끊긴다(hardware_robot.launch.py 주석).
        UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE'),
        DeclareLaunchArgument('robot', default_value='agent1'),
        DeclareLaunchArgument('use_pwm', default_value='true'),
        DeclareLaunchArgument('use_imu', default_value='true'),
        Node(package='hwt9053_driver', executable='hwt9053_node', name='hwt9053_node',
             namespace=robot, output='screen', condition=use_imu,
             parameters=[_params('hwt9053_driver', 'hwt9053_params.yaml', 'hwt9053_node')]),
        # hwt9053_madgwick.launch.py 와 같은 설정. TF 는 끈다 — 여러 대가 같은 프레임 이름을 내면 /tf 가 섞인다.
        Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
             name='imu_filter', namespace=robot, output='screen', condition=use_imu,
             parameters=[{'use_mag': False, 'world_frame': 'enu', 'publish_tf': False,
                          'stateless': False, 'remove_gravity_vector': False}],
             remappings=[('imu/data', 'imu/data_filtered')]),
        Node(package='thruster_pwm_control', executable='pwm_node', name='pwm_node',
             namespace=robot, output='screen', condition=use_pwm,
             parameters=[_params('thruster_pwm_control', 'thruster_pwm_params.yaml', 'pwm_node')]),
        Node(package='thruster_pwm_control', executable='cascade_controller_node',
             name='cascade_controller', namespace=robot, output='screen',
             parameters=[_params('thruster_pwm_control', 'heading_hold_params.yaml',
                                 'cascade_controller'),
                         # 헤딩은 velocity_loop 가 잡는다: 유지 OFF, angular.z 가 곧 N.
                         {'hold_enabled': False, 'manual_yaw_gain': 1.0}]),
        Node(package='thruster_pwm_control', executable='thruster_bridge',
             name='thruster_bridge', namespace=robot, output='screen'),
        Node(package='gtbot_formation', executable='velocity_loop', output='screen',
             parameters=[{'robot': robot, 'heading_mode': 'bearing',
                          'yaw_source': 'imu', 'odom_source': 'est',
                          'v_max': 0.2, 'kv': 1.0, 'kpsi': 0.18,
                          'e_deadband': 0.03, 'k_yaw_off': 0.005,
                          'vref_tau': 0.5, 'imu_yaw_sign': -1.0}],
             remappings=[(['/', robot, '/imu'], ['/', robot, '/imu/data_filtered'])]),
    ])
