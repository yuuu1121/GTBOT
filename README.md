# GTBOT-MAIN — 메인 수상선 워크스페이스

저장소 루트가 곧 colcon 워크스페이스다. 에이전트(gtbot) 코드는 `main` 브랜치의 `hero_ws_src/`에 있다.

| 경로 | 역할 |
|:--|:--|
| `src/gtbot_formation` | `koopman_formation`(편대 제어), `platform_perception`, `pwm_platform.launch.py` |
| `src/gtbot_lidar_cluster/src/ouster_cluster` | 반사판 검출 (CUDA 없으면 CPU로 빌드) |
| `sim/` | `koopman_formation`이 import하는 모델·최적화 코드. 워크스페이스 루트에 있어야 한다 |
| `src/ouster-ros`, `config/ouster` | LiDAR 드라이버(서브모듈)와 설정 |
| `src/thruster_pwm_control`, `hwt9053_driver`, `gtbot_gnss`, `serial_cmd*` | 수상선 구동·센서 |

```bash
git submodule update --init --recursive
colcon build --symlink-install && source install/setup.bash
# 1) LiDAR 드라이버와 heading_hold.launch.py(IMU + 수상선 조종)를 먼저 띄운다
# 2) 지각 + 편대 제어
ros2 launch gtbot_formation pwm_platform.launch.py            # imu_topic:=/imu/data_filtered 기본
```

`sim/`은 자동으로 찾는다(패키지 위치에서 위로 올라가며 탐색). 다른 곳에 두면 `export GTBOT_WS_ROOT=<sim의 상위 폴더>`.
의존: `python3-numpy`, `python3-scipy`, `ros-$ROS_DISTRO-pcl-ros`, `ros-$ROS_DISTRO-pcl-conversions`.

코드 안의 로봇 이름 `gtbot·gtbot2·gtbot3`은 런치가 `agent1·agent2·agent3` 토픽으로 리맵한다.
에이전트 초기 배치는 플랫폼 기준 (1.5, 0), (-0.75, ±1.3) m 근처여야 트랙이 순서대로 붙는다.
모든 기기가 같은 `ROS_DOMAIN_ID`여야 한다.

실기 검증 전 항목: 플랫폼 IMU yaw 부호. `platform_perception`은 z-아래 프레임 yaw를 가정하는데 madgwick 출력은 z-위다. 수상선이 회전할 때 추정 위치가 반대로 돌면 이 부호가 원인이다.
