# hero_ws_src — 에이전트(gtbot) 워크스페이스 소스

에이전트 한 대의 `~/ros2_ws/src`에 넣을 패키지 모음. 메인 수상선 코드는 `GTBOT-MAIN` 브랜치에 있다.

| 패키지 | 역할 |
|:--|:--|
| `gtbot_formation` | `velocity_loop`(속도·헤딩 제어), `pwm_agent.launch.py`. `src/gtbot_formation`의 사본 |
| `thruster_pwm_control` | `pwm_node`, `cascade_controller_node`, `thruster_bridge`(편대 출력 → cmd_vel) |
| `hwt9053_driver` | IMU 드라이버 |
| `serial_cmd`, `serial_cmd_msgs`, `gtbot_gnss` | 동기 명령, GNSS |

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch gtbot_formation pwm_agent.launch.py                  # 이 로봇 = agent2 (수상선 웹의 A2)
ros2 launch gtbot_formation pwm_agent.launch.py use_pwm:=false   # 모터 없이 드라이런
ros2 launch gtbot_formation pwm_agent.launch.py robot:=agent1    # 다른 로봇
```

토픽은 전부 `/<robot>/` 아래다(기본 `/agent2/...`). IMU는 `imu-madgwick.service`가 `/agent2/imu/...`를 내므로
런치는 기본으로 띄우지 않는다(`use_imu:=true`로 켤 때는 서비스를 먼저 멈출 것). 위치 추정 `/agent2/state_est`와 지령 `/agent2/accel_cmd`는 메인 수상선이 낸다. 지령이 없으면 전 채널 중립(1500µs)이다.
출력 제한(`AXIS_GAIN`, `YAW_CMD_MAX` 등)은 `pwm_agent.launch.py` 위쪽 상수로 agent1과 같게 둔다.

의존: `ros-$ROS_DISTRO-imu-filter-madgwick`, `python3-smbus2`, `python3-numpy`, `python3-yaml`.
메인 수상선과 같은 `ROS_DOMAIN_ID`여야 한다. `heading_hold.launch.py`와 동시에 띄우지 말 것.

물에서 맞출 것: `thruster_bridge`의 `axis_gain`(축 부호·크기), `velocity_loop`의 `imu_yaw_sign`·`kpsi`.
부호 기본값은 코드 규약에서 유도했고 실기 검증 전이다. 첫 시험은 `use_pwm:=false`로 `/<robot>/thruster_pwm_cmd` 부호부터 확인한다.

주의: 이 폴더와 `src/`에 같은 이름의 패키지가 있어 저장소 루트에서 `colcon build`를 하면 중복 오류가 난다. 루트에서는 `--base-paths src`를 붙인다.
