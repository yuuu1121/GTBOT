# GTBot Raspberry Setup

수중로봇(GTBot) 라즈베리파이 5 ROS2(Jazzy) 워크스페이스.

## 패키지

| 패키지 | 내용 |
|--------|------|
| [`thruster_pwm_control`](src/thruster_pwm_control/) | T200 + Basic ESC(BESC30-R3) 4채널 PWM 스러스터 제어 (PCA9685, 키보드 텔레옵) |
| [`hwt9053_driver`](src/hwt9053_driver/) | WitMotion HWT9053-485 IMU 드라이버 (Modbus RTU, madgwick 융합) |
| [`serial_cmd`](src/serial_cmd/) | CP2102 시리얼 텍스트 명령 전송. 여러 Pi 시각 지정 동시 실행(broadcast/receiver) + 1001 주기 재동기화 |
| [`serial_cmd_msgs`](src/serial_cmd_msgs/) | `ScheduledCmd`, `CmdAck`, `ExposureSchedule`, `FramePeak` 메시지 (명령 PC 에도 빌드 필요) |
| [`stellarhd_cam`](src/stellarhd_cam/) | stellarHD USB 카메라 퍼블리셔 + 노출 시각표 (serial_cmd `cam` 모드가 셔터에 맞춰 마커를 켜는 데 씀) |

## 빌드

이 레포 루트가 colcon 워크스페이스다 (`src/` 포함).

```bash
# 의존성 (최초 1회)
sudo apt install ros-jazzy-imu-tools python3-pymodbus python3-smbus2 python3-serial
sudo usermod -aG dialout $USER      # 시리얼 권한, 재로그인 필요

source /opt/ros/jazzy/setup.bash
cd <레포 루트>
colcon build
source install/setup.bash
```

IMU udev 규칙 등 하드웨어 셋업은 [`hwt9053_driver` README §3](src/hwt9053_driver/README.md) 참고.

## 실행

```bash
# 스러스터: PWM 노드 + 키보드 텔레옵 (별도 터미널)
ros2 launch thruster_pwm_control thruster_pwm.launch.py
ros2 run thruster_pwm_control keyboard_node

# IMU (madgwick 융합 권장)
ros2 launch hwt9053_driver hwt9053_madgwick.launch.py

# 시리얼 명령: 각 Pi 에서 수신 노드, 명령 PC 에서 송신 노드 (시계는 chrony 로 맞춰둘 것)
ros2 launch serial_cmd receiver.launch.py
ros2 launch serial_cmd broadcast.launch.py

# 카메라 (이 Pi): 영상 + 노출 시각표. broadcast 에서 cam / camcal 로 마커 발광을 셔터에 맞춤
ros2 launch stellarhd_cam camera.launch.py
```

자세한 배선·파라미터·트러블슈팅은 각 패키지의 README 참고.
