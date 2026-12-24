#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
HWT9053 원시데이터 + imu_filter_madgwick 융합 + RViz2 (ROS2)

센서 내장 자세(Euler/쿼터니언)는 pitch를 못 잡는 등 신뢰 불가.
대신 정상인 원시 데이터(/imu/data_raw = 가속도+자이로, /imu/mag = 자기장)를
imu_filter_madgwick 로 융합해 올바른 orientation(/imu/data)을 얻는다.
  - roll/pitch: 가속도+자이로 -> 정확
  - yaw: 자기장 -> 국소 간섭 심하면 use_mag:=false 로 (gyro 상대 yaw)

use_mag 인자로 자기장 사용 여부 토글:
  ros2 launch hwt9053_driver hwt9053_madgwick.launch.py use_mag:=false

IMU 토픽은 전부 /<ns>/ 아래로 나간다 (기본 ns:=agent2):
  /agent2/imu/data_raw, /agent2/imu/mag, /agent2/imu/data, /agent2/imu/rpy,
  /agent2/imu/data_filtered
  ns:=agent1 처럼 바꾸거나, ns:='' 로 접두어 없이(/imu/...) 낼 수 있다.
노드 이름·서비스(/hwt9053_node/...)·TF 프레임은 그대로다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def _imu_nodes(context):
    """ns 인자에 맞춰 IMU 토픽에 /<ns>/ 접두어를 붙인 센서 노드 + madgwick 을 만든다."""
    pkg_share = get_package_share_directory('hwt9053_driver')
    sensor_launch = os.path.join(pkg_share, 'launch', 'hwt9053.launch.py')

    ns = LaunchConfiguration('ns').perform(context).strip('/')
    prefix = f'/{ns}/' if ns else ''   # 비어 있으면 상대 이름 그대로(/imu/...)

    def t(name):
        return prefix + name

    # 센서 노드: 원시 데이터 공급용. publish_tf 는 madgwick 담당.
    # 포함된 launch 안의 노드에는 SetRemap 으로 리맵을 건다.
    hwt9053 = GroupAction([
        SetRemap('imu/data', t('imu/data')),
        SetRemap('imu/data_raw', t('imu/data_raw')),
        SetRemap('imu/mag', t('imu/mag')),
        SetRemap('imu/rpy', t('imu/rpy')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sensor_launch),
            launch_arguments={'publish_tf': 'false'}.items(),
        ),
    ])

    # madgwick: 원시데이터 융합 -> orientation. 출력은 imu/data_filtered 로 리맵해
    # 센서 노드의 (신뢰불가) imu/data 와 충돌 방지. TF(base_link->imu_link)는 madgwick 담당.
    madgwick = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter',
        output='screen',
        parameters=[{
            'use_mag': ParameterValue(LaunchConfiguration('use_mag'), value_type=bool),
            'world_frame': 'enu',
            'publish_tf': True,
            'fixed_frame': 'base_link',   # base_link -> imu_link TF 발행
            'stateless': False,
            'remove_gravity_vector': False,
        }],
        remappings=[
            ('imu/data_raw', t('imu/data_raw')),
            ('imu/mag', t('imu/mag')),
            ('imu/data', t('imu/data_filtered')),  # 센서 노드 imu/data 와 충돌 방지
        ],
    )
    return [hwt9053, madgwick]


def generate_launch_description():
    pkg_share = get_package_share_directory('hwt9053_driver')
    rviz_config = os.path.join(pkg_share, 'rviz', 'imu_view.rviz')
    use_mag_arg = DeclareLaunchArgument(
        'use_mag', default_value='false',
        description='자기장으로 yaw 보정 여부. 이 로봇은 자기장 간섭이 심해(≈4255µT) '
                    '기본 false(자이로 상대 yaw, 시작 0). 절대 방위 필요시 true')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='RViz2 실행 여부. SSH/헤드리스나 다른 런치에 포함할 때 false')

    ns_arg = DeclareLaunchArgument(
        'ns', default_value='agent2',
        description="IMU 토픽 접두어. /<ns>/imu/... 로 나간다. '' 이면 접두어 없음")

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', rviz_config], output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([use_mag_arg, use_rviz_arg, ns_arg,
                              OpaqueFunction(function=_imu_nodes), rviz])
