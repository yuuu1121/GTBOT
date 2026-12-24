# GTBot Raspberry Setup

수중로봇(GTBot) 라즈베리파이 5 ROS2(Jazzy) 워크스페이스.

## 패키지

| 패키지 | 내용 |
|--------|------|
| [`thruster_pwm_control`](src/thruster_pwm_control/) | T200 + Basic ESC(BESC30-R3) 4채널 PWM 스러스터 제어 (PCA9685, 키보드 텔레옵) |
| [`hwt9053_driver`](src/hwt9053_driver/) | WitMotion HWT9053-485 IMU 드라이버 (Modbus RTU, madgwick 융합) |
| [`gtbot_gnss`](src/gtbot_gnss/) | ZED-F9P + NTRIP RTK 측위 (`gnss/fix` NavSatFix, 실시간 지도, CSV) |

## 빌드

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

## 실행

```bash
# 스러스터: PWM 노드 + 키보드 텔레옵 (같은 터미널에서 키 조작)
ros2 launch thruster_pwm_control thruster_pwm.launch.py

# IMU (madgwick 융합 권장)
ros2 launch hwt9053_driver hwt9053_madgwick.launch.py

# GNSS RTK (위치 + 실시간 지도)
ros2 launch gtbot_gnss gnss.launch.py
```

자세한 배선·파라미터·트러블슈팅은 각 패키지의 README 참고.
