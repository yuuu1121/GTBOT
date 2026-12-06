# gtbot_lidar_cluster

Ouster OS0-128-SR 라이다로 **스텝블록 표적**(2단 블록 + 반사 테이프 앵커)을 **10 Hz 실시간 6-DoF**
(위치 + roll/pitch/yaw)로 검출하는 ROS 2 Humble 워크스페이스. 검출기 → STL 모델 ICP →
밝기 yaw(옵션) → KF 순서이고, 라이다 내장 IMU로 수평을 맞춘다. 최종 출력은 `/step_block/pose_kf`.

표적은 **Assem1 인쇄본** 하나다 — 아래층 115×115×70 mm, 3 mm 판, 위층 60×60×70 mm(중심 22.5 mm 치우침), ICP 모델
`models/StepBlockTarget_assem1.STL`(CAD `Assem1_cad_original.STL`의 외곽). 옛 h70 인쇄본(치우침 27 mm, 판 없음)은 2026-12-01부터 쓰지 않는다. PC(x86)에서 검증했다 (2026-10-06, 태그 `pc-2026-10-06`).
Jetson에서는 아직 돌려보지 않았다.

## 설치

### 1. 저장소와 의존성

```bash
sudo apt install -y python3-colcon-common-extensions python3-rosdep
git clone https://github.com/HERO-Lab-POSTECH/gtbot_lidar_cluster.git
cd gtbot_lidar_cluster
sudo rosdep init; rosdep update            # rosdep을 처음 쓰는 머신만
rosdep install --from-paths src --ignore-src -y   # PCL, Eigen, rosbag2 등 package.xml 의존성
```

### 2. ouster-ros 드라이버 (소스 빌드)

apt `ros-humble-ouster-ros` 0.15.1은 센서 FW 3.1.0에서 시작 즉시 죽으므로(ouster-ros #577)
`ros2-v0.14.0`을 소스 빌드한다:

```bash
sudo apt install -y ros-humble-tf2-eigen libjsoncpp-dev libspdlog-dev libcurl4-openssl-dev
mkdir -p ~/ouster_ros_ws/src && cd ~/ouster_ros_ws/src
git clone -b ros2-v0.14.0 --recurse-submodules https://github.com/ouster-lidar/ouster-ros.git
cd ~/ouster_ros_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 3. 빌드

```bash
cd gtbot_lidar_cluster
source /opt/ros/humble/setup.bash
colcon build --packages-select ouster_cluster --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select ouster_cluster   # 300개. StepBlockIcp.PerturbedInitAndQuadrants 1개는 기지 실패(ICP yaw 편향)
```

### 4. `~/.bashrc`

```bash
source /opt/ros/humble/setup.bash
source ~/ouster_ros_ws/install/setup.bash
source ~/gtbot_lidar_cluster/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=~/gtbot_lidar_cluster/fastdds_shm.xml   # DDS 유실 방지, 필수
```

## 실행

센서는 **2048×10 모드**여야 한다 (재부팅 후 되돌아갈 수 있음 —
`ros2 topic echo --once --no-arr /ouster/points | grep width`로 2048 확인).

```bash
# 센서 확인 (status: RUNNING)
curl -s http://<센서IP>/api/v1/sensor/metadata/sensor_info

# 터미널 1 — 드라이버
ros2 launch ouster_ros sensor.launch.xml sensor_hostname:=<센서IP> \
  udp_dest:=<호스트IP> viz:=false proc_mask:="IMU|PCL" point_type:=original \
  timestamp_mode:=TIME_FROM_ROS_TIME    # 스탬프를 PC 시계(chrony)로 — 에이전트 로봇 IMU와 맞추기 위해 필수

# 터미널 2 — 스텝블록 노드
ros2 launch ouster_cluster step_block.launch.py

# 확인
ros2 topic hz /step_block/pose_kf     # 10 Hz
```

launch 인자:

| 인자 | 기본 | 뜻 |
|---|---|---|
| `photo_yaw` | `false` | 밝기 비율 yaw 단계. h70은 표면 재질·띠 위치가 모델과 안 맞아 끈다 |
| `agent_imu` | `true` | 표적(에이전트) 회전을 IMU가 알려준다는 가정으로 KF 각속도 과정잡음 0.5. 표적이 혼자 도는데 그걸 재는 IMU가 없으면 `false`(500) |

- 노드를 켠 뒤 **1 s는 센서를 움직이지 말 것** (IMU 정렬이 자이로 bias를 잡는다). IMU 정렬이
  유효한지는 `/step_block/level`의 z (1이면 유효).
- 출력은 기본적으로 원본 `os_lidar` 프레임(IMU 정렬은 내부용). 시작 시 고정 파라미터
  `output_frame=leveled`로 설정하면 중력 정렬 프레임.
- RViz는 Fixed Frame `os_lidar`, PointCloud2 Reliability = **Best Effort**.

bag으로 평가 (ROS 노드 없이):

```bash
ros2 bag record -o <이름> /ouster/points /ouster/imu /ouster/metadata
ros2 run ouster_cluster step_block_bag_eval <bag_dir> --icp --kf --csv out.csv   # h70 기본값(`--param key=value`로 A/B)
```

파라미터 표·출력 토픽·IMU 정렬 세부·트러블슈팅은 **[RUN_MANUAL.md](RUN_MANUAL.md)** §3.1.
(`[Jetson — 반사판]` 표시가 붙은 절은 더 이상 쓰지 않는 옛 파이프라인 기록이다.)

## 성능

- PC (Ryzen 5 7600): 프레임당 ≈6 ms. 흔들림 bag 검출 97 %, KF 발산 0. 정지 bag 16개 통과

## 저장소 구조

```
README.md · RUN_MANUAL.md · CHANGELOG.md · fastdds_shm.xml
src/ouster_cluster/
  include/ouster_cluster/   헤더 온리 알고리즘: imu_leveling, anchor_detect, step_block_detect,
                            step_block_icp, step_block_photo, step_block_kf, step_block_output
  src/        step_block_node · step_block_bag_eval
  launch/     step_block.launch.py — 튜닝된 파라미터 기준값 + photo_yaw/agent_imu 인자
  models/     StepBlockTarget_assem1.STL (ICP 모델 · RViz 메시) · Assem1_cad_original.STL (CAD 원본) · StepBlockTarget_h70.STL (옛 인쇄본) · head_어셈블리.SLDASM (CAD 원본)
              StepBlockTarget.STL (옛 v3 인쇄본 — 합성 테스트 전용, 실행에는 안 씀)
  test/       gtest 300개
```

옛 반사판(14×10 cm 판) 파이프라인 — `ouster_cluster_node`, `box_detect_node`, `gpu_frontend`,
`bev_*`/`plane_detect` 헤더, `ouster_cluster.launch.py` — 는 더 이상 쓰지 않는다. 코드만 남아 있다.

## 변경 규칙

수정할 때마다 [CHANGELOG.md](CHANGELOG.md) `[Unreleased]`에 한 줄, 커밋 메시지는
`영역: 요약`. 기기에서 검증한 시점은 태그로 남긴다 (`pc-YYYY-MM-DD`).
