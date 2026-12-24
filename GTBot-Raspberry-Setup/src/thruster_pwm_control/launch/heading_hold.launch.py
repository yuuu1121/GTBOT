#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
헤딩 유지 캐스케이드 PID 전체 스택.

  IMU(hwt9053) + madgwick ─▶ cascade_controller ◀─ heading_teleop(cmd_vel)
                                   │ thruster_pwm_cmd
                                   ▼
                               pwm_node ─▶ PCA9685 ─▶ ESC

인자:
  use_pwm:=false   pwm_node 없이 드라이런 (thruster_pwm_cmd 만 확인, 모터 안 돎)
  use_teleop:=false  키보드 텔레옵 없이 (외부에서 cmd_vel 발행)
  use_mag:=true    madgwick 에 자기장 사용 (기본 false: 자이로 상대 yaw)
  use_imu:=true|false  IMU 드라이버를 여기서 띄울지. 기본은 자동 — imu-madgwick.service 가 돌고 있으면
                   false(같은 시리얼 포트를 또 열면 '센서 연결 실패'로 죽는다), 아니면 true
  imu_ns:=agent2   제어기가 읽을 IMU 토픽 접두어(/<imu_ns>/imu/...). 기본은 자동 — 서비스가 돌면 agent2,
                   아니면 '' (접두어 없는 /imu/...).
                   ★ 접두어 없는 /imu/... 는 같은 ROS_DOMAIN_ID 의 메인 수상선 IMU 와 이름이 같다. 이 로봇
                   IMU 가 안 뜬 채로 그걸 읽으면 수상선 방위로 헤딩을 잡아 제자리 회전한다(2026-12-22 실측).
"""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _imu_service_running():
    try:
        return subprocess.run(['systemctl', '--user', 'is-active', '--quiet',
                               'imu-madgwick.service'], timeout=5).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def _controller(context, hold_params):
    ns = LaunchConfiguration('imu_ns').perform(context).strip('/')
    prefix = f'/{ns}/' if ns else ''
    return [Node(
        package='thruster_pwm_control', executable='cascade_controller_node',
        name='cascade_controller', output='screen',
        parameters=[hold_params, {'imu_filtered_topic': prefix + 'imu/data_filtered',
                                  'imu_raw_topic': prefix + 'imu/data_raw'}],
    )]


def generate_launch_description():
    share = get_package_share_directory('thruster_pwm_control')
    pwm_params = os.path.join(share, 'config', 'thruster_pwm_params.yaml')
    hold_params = os.path.join(share, 'config', 'heading_hold_params.yaml')
    imu_launch = os.path.join(get_package_share_directory('hwt9053_driver'),
                              'launch', 'hwt9053_madgwick.launch.py')

    use_pwm = DeclareLaunchArgument('use_pwm', default_value='true')
    use_teleop = DeclareLaunchArgument('use_teleop', default_value='true')
    use_mag = DeclareLaunchArgument('use_mag', default_value='false')
    svc = _imu_service_running()
    use_imu = DeclareLaunchArgument('use_imu', default_value='false' if svc else 'true')
    imu_ns = DeclareLaunchArgument('imu_ns', default_value='agent2' if svc else '')

    imu = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(imu_launch),
        launch_arguments={
            'use_rviz': 'false',
            'ns': LaunchConfiguration('imu_ns'),
            'use_mag': LaunchConfiguration('use_mag'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_imu')),
    )

    controller = OpaqueFunction(function=_controller, args=[hold_params])

    pwm = Node(
        package='thruster_pwm_control', executable='pwm_node', name='pwm_node',
        parameters=[pwm_params], output='screen',
        condition=IfCondition(LaunchConfiguration('use_pwm')),
    )

    teleop = Node(
        package='thruster_pwm_control', executable='heading_teleop_node',
        name='heading_teleop', parameters=[hold_params], output='screen',
        condition=IfCondition(LaunchConfiguration('use_teleop')),
    )

    return LaunchDescription([
        use_pwm, use_teleop, use_mag, use_imu, imu_ns,
        imu, controller, pwm, teleop,
        RegisterEventHandler(OnProcessExit(
            target_action=teleop,
            on_exit=[EmitEvent(event=Shutdown(reason='heading_teleop 종료'))],
        )),
    ])
