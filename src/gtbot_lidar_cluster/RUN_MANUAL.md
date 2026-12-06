# Ouster OS0 실행 매뉴얼

OS-0-128-SR 라이다 드라이버 + 검출 노드 켜는 순서. 절 제목의 **[공통]/[Jetson]/[PC]** 가
어느 기기 기준인지 표시한다 — Jetson은 반사판 파이프라인(2026-07-17), PC는 스텝블록
6-DoF 파이프라인(2026-10-06). 경로 `~/gtbot_ws/ouster_os0`는 Jetson 워크스페이스이고 PC는
`~/Share/work/gtbot/gtbot_lidar_cluster`다.

## 0. 사전 조건 [공통]

- 라이다 전원: 12/24V DC 별도 공급 (30W+ 권장, 이더넷만으론 안 켜짐)
- 이더넷: 전용 USB 어댑터 `enx00051bd31031` 에 연결 (NetworkManager 프로필 `ouster-os0`, link-local, 자동 연결)
- **DDS 공유메모리 프로파일 (2026-07-17 필수)**: ROS를 띄우는 **모든 터미널**에서
  launch 전에 아래 export가 되어 있어야 함 (`~/.bashrc`에 넣는 것 권장):

  ```bash
  export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/gtbot_ws/ouster_os0/fastdds_shm.xml
  ```

  이유: 기본 FastDDS는 같은 젯슨 안에서도 UDP 루프백으로 보내는데, ~430KB
  포인트클라우드가 작은 소켓 버퍼에서 조각 단위로 유실돼 `/ouster/points`가
  실효 ~9Hz(200~600ms 구멍)로 떨어졌음. 이 프로파일은 호스트 내 전송을
  공유메모리(16MB 세그먼트)로 바꿔 유실 0 · 10.0Hz를 보장한다. 다른 PC의
  구독자에겐 자동으로 UDP 폴백(8MB 버퍼). 커널 쪽 짝은
  `/etc/sysctl.d/60-ouster-rmem.conf` (rmem/wmem 상향, 이미 영구 적용됨).
  한쪽 프로세스만 export가 빠져도 그 구간은 UDP로 떨어져 유실이 재발할 수 있음.

## 1. 라이다 IP 확인 [공통]

link-local IP는 부팅마다 바뀔 수 있음. 현재값: **라이다 169.254.80.193 / 호스트 169.254.47.142**

```bash
# 라이다 IP 탐색 (mDNS)
avahi-browse -rt _roger._tcp
# 또는
avahi-resolve -4 -n os-122504000795.local

# 호스트(내) IP 확인
ip -4 addr show enx00051bd31031

# 센서 살아있나 확인 (status: RUNNING 이면 정상)
curl -s http://169.254.80.193/api/v1/sensor/metadata/sensor_info
```

전원 켠 직후 30초~1분은 `status: INITIALIZING` — 이때 드라이버를 켜면
`poll_client() returned error or timed out` 경고가 반복된다. RUNNING 될 때까지
기다렸다 켜거나, 이미 켰다면 센서가 올라오면 자동 복구되니 그냥 둬도 된다.

## 2. 드라이버 실행 (터미널 1) [공통 — PC는 아래 소스 빌드 주의 참조]

> **x86 개발 PC 주의 (2026-09-17)**: apt `ros-humble-ouster-ros` 0.15.1은 센서
> FW 3.1.0에서 시작 즉시 `Field 'WINDOW' not found in LidarScan`으로 죽는다
> (ouster-ros [#577](https://github.com/ouster-lidar/ouster-ros/issues/577),
> 0.14.1 이하는 정상, apt에는 0.15.1만 있음). 이 PC는 apt 패키지를 제거하고
> `~/Share/work/gtbot/ouster_ros_ws`(ouster-ros `ros2-v0.14.0` 소스 빌드)를
> 쓴다 — `~/.bashrc`가 `/opt/ros/humble` 뒤에 그 `install/setup.bash`와
> `FASTRTPS_DEFAULT_PROFILES_FILE`을 자동 source/export 하므로 새 터미널이면 아래
> 명령을 그대로 쓰면 된다. `ros2 pkg prefix ouster_ros`가 `ouster_ros_ws/install/...`
> 를 가리키면 정상. README 요구사항의 "apt 설치" 문구는 Jetson 기준이니 이 PC에서
> 다시 apt로 깔지 말 것.

```bash
source /opt/ros/humble/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/gtbot_ws/ouster_os0/fastdds_shm.xml  # bashrc에 있으면 생략
ros2 launch ouster_ros sensor.launch.xml \
  sensor_hostname:=169.254.80.193 \
  udp_dest:=169.254.47.142 \
  viz:=false \
  proc_mask:="IMU|PCL" \
  point_type:=original \
  timestamp_mode:=TIME_FROM_ROS_TIME
```

- IP가 바뀌었으면 1번에서 찾은 값으로 교체
- `timestamp_mode:=TIME_FROM_ROS_TIME` (2026-10-14) — `/ouster/points`·`/ouster/imu` 스탬프를
  센서 내부 시계가 아니라 **PC 시계**로 찍는다. 로봇 PC들은 GTGUI(chrony)로 한 시계에
  맞춰져 있으므로 이렇게 해야 다른 로봇(에이전트)의 IMU 스탬프와 비교할 수 있다. 기본값
  (센서 시계, 부팅 후 초)으로 찍은 bag은 상대 시간만 쓰는 지금 파이프라인에서는 그대로
  돌지만 에이전트 IMU와는 맞출 수 없다. 패킷 수신 지터는 ms급(30°/s 흔들림에서 0.03°).
- `udp_dest`가 옛 IP로 센서에 박혀 있어도 드라이버가 자동 교정함
- 성공 시 `/ouster/points` 10Hz + `/ouster/imu` 발행 (QoS **BEST_EFFORT**)
- **CPU 절감 인자** (2026-07-17, Jetson 대비):
  - `proc_mask:="IMU|PCL"` — IMG(2D 이미지 6종)/SCAN(LaserScan)/TLM 프로세서 끔.
    기본값은 전부 켜져 있어 드라이버 CPU를 낭비함. 라이브 `param set`으로는
    반영 안 됨(시작 시 1회 읽음) — 반드시 launch 인자로.
  - `point_type:=original` (2026-07-20 변경) — **Point-LIO가 포인트별
    타임스탬프 `t` 필드를 요구**해서 xyzi(32B)에서 original(48B)로 되돌림.
    original에는 `intensity`(signal, float32)와 `reflectivity`(uint16)가 둘 다
    있어 ouster_cluster는 수정 없이 그대로 동작 (`scalar_field: intensity` 유지).
    메시지가 포인트당 48바이트로 커지지만 SHM 프로파일로 유실 없음.
    Point-LIO를 안 쓸 때는 `point_type:=xyzi`로 낮춰도 됨 (뎁스이미지 등
    이미지 토픽은 point_type이 아니라 proc_mask의 IMG가 결정 — 계속 꺼져 있음).

확인:

```bash
ros2 topic hz /ouster/points --window 20
```

## 3. ouster_cluster 노드 실행 (터미널 2) [Jetson — 반사판]

```bash
source /opt/ros/humble/setup.bash
source ~/gtbot_ws/ouster_os0/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/gtbot_ws/ouster_os0/fastdds_shm.xml  # bashrc에 있으면 생략
ros2 launch ouster_cluster ouster_cluster.launch.py
```

출력 토픽:

| 토픽 | 내용 |
|:--|:--|
| `/ouster_cluster/points_filtered` | 고도각 필터 직후 원시 클라우드 (필터 효과 눈 확인용) |
| `/ouster_cluster/bev_density` | BEV 밀도 맵 (intensity = 밀도값) |
| `/ouster_cluster/bev_lines` | BEV 선분 (MarkerArray, 마젠타=후보 / 초록=판 판정) |
| `/ouster_cluster/boxes` | 확정 박스 (MarkerArray, recover→fit→tracker 경로) |

(`/ouster_cluster/points`, `/ouster_cluster/debug_clusters`는 2026-07 코드
정리에서 옛 detect 경로와 함께 제거됨 — RViz에 디스플레이가 남아 있으면
"no messages"가 정상)

## 3.1. step_block 노드 실행 (터미널 2) [PC — 스텝블록 6-DoF]

반사판 노드 대신 띄운다 (둘을 같이 띄울 이유는 없다). 센서는 **2048×10 모드**여야
하고(재부팅 후 되돌아갈 수 있음 — `ros2 topic echo --once --no-arr /ouster/points | grep width`
로 2048 확인), 드라이버는 §2의 PC 소스 빌드가 source돼 있어야 한다.

```bash
source /opt/ros/humble/setup.bash
source ~/Share/work/gtbot/gtbot_lidar_cluster/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=~/Share/work/gtbot/gtbot_lidar_cluster/fastdds_shm.xml  # bashrc에 있으면 생략
ros2 launch ouster_cluster step_block.launch.py
```

- 켠 직후 **1 s는 센서를 움직이지 말 것** — IMU 정렬이 정지 구간에서 자이로 bias를 잡는다.
- 출력: `/step_block/pose_kf`(최종), `/step_block/twist_kf`, `/step_block/level`(x=roll°,
  y=pitch°, z=1이면 IMU 정렬 유효), `/step_block/markers`(CAD 메시·에지·텍스트), 진단
  점구름 `/step_block/tape`·`lower`·`upper`·`edges`·`icp_hits`. 파라미터 표는 README.
- 출력은 기본적으로 원본 `os_lidar` 프레임(IMU 정렬은 내부용)이며, 시작 시 고정 파라미터 `output_frame=leveled`로 바꾸면 중력 정렬 프레임이다. IMU가 끊기면 2 s마다 경고하고 raw 경로로 돌아간다.
- 라이브 파라미터 예: `ros2 param set /step_block_node timing_log true`,
  `ros2 param set /step_block_node photo_yaw_enable false`. `imu_*` 파라미터는 시작 시
  고정(read-only) — 바꾸려면 launch 인자/재시작.
- 오프라인 평가(ROS 노드 없이): `ros2 bag record -o <이름> /ouster/points /ouster/imu
  /ouster/metadata` 로 10 s 녹화 후
  `ros2 run ouster_cluster step_block_bag_eval <bag_dir> --icp --kf --csv out.csv`
  (`--param key=value` 반복으로 A/B, 예 `--param imu_level_enable=false`).

### 3.1.1 주요 파라미터 (launch 기준값)

| 단계 | 파라미터 | 기본 | 뜻 |
|---|---|---|---|
| 검출기 | `anchor_refl_min` | 150 | 반사 테이프 앵커 reflectivity 문턱 |
| | `zbase_lock_frames` / `zbase_lock_max_age` | 10 / 30 | 바닥 높이 잠금 프레임 수 / 유지 한계 |
| ICP | `edge_mode` | 2 | 에지 항 모드 (실루엣 중점 잔차) |
| | `support_tilt_enable`, `support_tilt_limit_deg` | true, 5 | 받침 기울기 사전·한계 |
| 밝기 yaw | `photo_yaw_enable`, `photo_min_face_cols` | true, 10 | 두 면 signal 비율 yaw, 면당 최소 컬럼 |
| KF | `kf_accel_std` / `kf_alpha_std` | 1.0 / 500 | 가속도·각가속도 과정잡음 (IMU 없는 경로) |
| | `kf_imu_rate_bias_std` | 0.5 | IMU 유효 시 각속도 상태(자이로 대비 잔차율) 과정잡음 |
| | `kf_gate_chi2`, `kf_reset_frames`, `kf_yaw_floor_deg` | 11.3, 10, 0.7 | 측정 게이트, 연속 기각 리셋, yaw 측정 σ 바닥 |
| IMU 정렬 | `imu_level_enable` | true | 끄면 원본 점구름 (IMU 없는 기존 경로와 동일) |
| | `imu_level_tau_s`, `imu_level_max_age_s`, `imu_level_time_offset_s` | 2.0, 0.5, 0.05 | 상보 필터 시정수, IMU 끊김 한계, 스캔 중간시각 오프셋 |
| | `imu_level_kf_accel_std` | 2.0 | IMU 유효 시 `kf_accel_std` 대체값 |

### 3.1.2 IMU 수평 정렬 세부

- `/ouster/metadata`에서 IMU→라이다 회전을 읽는다(없으면 Ouster 기본: IMU x/y 반전).
  평행이동과 스캔 내 deskew는 하지 않는다.
- 자이로 bias는 시작 후 정지 1 s(|ω| < 1°/s, |a| − g < 0.3 m/s²)에서 추정하고 그 뒤에도
  정지 조건에서만 갱신한다.
- IMU 유효 시 KF는 자이로 yaw 증분으로 예측하고 각속도 상태는 자이로 대비 잔차율이 된다
  (`kf_imu_rate_bias_std`). 대가: ICP yaw에 생긴 오프셋을 95 % 흡수하는 데 약 3 s.
- bag_eval CSV 열: `level_valid`, `level_roll_deg`, `level_pitch_deg`, `imu_roll_deg`,
  `imu_pitch_deg`(가속도계 저역만), `level_yaw_rate_deg`, `level_us`, `level_cpu_us`.

### 3.1.3 성능·한계 (PC, Ryzen 5 7600, 2026-10-06)

- 프레임당: 검출기 1.8 + ICP 3.2 + 밝기 yaw 0.6 + KF 0.01 + IMU 정렬 0.8 ≈ 6.4 ms 평균(최대 ≈12 ms)
- 흔들림 bag `tilt_01`(손으로 pitch −8..+5°, roll ±3°): 검출 97.4 %, KF 기각 2.6 %, 발산 0
  (IMU 정렬 끄면 61 % / 7.4 % / 5). 정지 bag 16개는 IMU 정렬 전후 출력 동일.
- 한계: 스캔 내 deskew 없음, 센서 평행이동 미보정, 상대 에이전트(표적 쪽) 기울기 미처리(상대 IMU
  수신 후 과제), KF yaw 게이트는 admission 공분산 방식이라 큰 측정 오프셋도 리셋 없이 수용될 수 있음,
  Jetson 미검증(GPU 코드 없음, x86 6 ms 기준 추정 30–40 ms).

## 3.5. Point-LIO 오도메트리 (터미널 3, 선택) [공통]

LiDAR-inertial odometry. 별도 워크스페이스 `~/gtbot_ws/point_lio_ros2`에 있음.
드라이버가 **`point_type:=original`로 떠 있어야 함** (포인트별 `t` 필드 필요).
상세(설정·튜닝·트러블슈팅·로컬 패치 목록): `~/gtbot_ws/point_lio_ros2/RUN_MANUAL.md`

```bash
source /opt/ros/humble/setup.bash
source ~/gtbot_ws/point_lio_ros2/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/gtbot_ws/ouster_os0/fastdds_shm.xml  # bashrc에 있으면 생략
ros2 launch point_lio mapping_ouster_os0.launch.py        # rviz:=true 로 RViz 동시 실행
```

- 설정: `~/gtbot_ws/point_lio_ros2/config/ouster_os0_128.yaml`
  (토픽 `/ouster/points`+`/ouster/imu`, 128빔, ns 타임스탬프, 이 개체
  센서 메타데이터에서 뽑은 IMU↔LiDAR 엑스트린식 포함)
- 출력: `/aft_mapped_to_init` (Odometry, world→body), `/cloud_registered`, `/path`
- TF: `camera_init` → `aft_mapped`
- **시작은 정지 상태에서** (기본 설정이 정적 초기화 전제 —
  움직이며 시작하려면 yaml의 `start_in_aggressive_motion` 참고)
- IMU 구독은 SensorDataQoS로 패치됨 (원본은 RELIABLE이라 드라이버의
  BEST_EFFORT 발행과 안 맞아 IMU가 아예 안 들어옴)

## 4. RViz 확인 [공통]

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/gtbot_ws/ouster_os0/fastdds_shm.xml  # bashrc에 있으면 생략
rviz2
```

- Fixed Frame: `os_lidar`
- PointCloud2 추가 → Topic 선택 → **Reliability = Best Effort** (안 하면 안 보임)
- [PC] 화면이 끊기면 RViz가 내장 GPU로 도는 것 — `__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia rviz2`
  (bag 재생은 `ros2 bag play <bag> --read-ahead-queue-size 30`)
- Color Transformer = Intensity, rainbow 기본: **빨강 = 낮은 값, 보라/파랑 = 높은 값**
- bev_density는 **Autocompute Intensity Bounds 끄고 Min 0 / Max 40 고정** 권장 —
  자동이면 상대 스케일이라 임계값을 바꿔도 화면엔 항상 빨강이 남는 착시가 생김

## 5. 종료 [공통]

각 터미널에서 `Ctrl+C`.

## 트러블슈팅 [공통]

| 증상 | 조치 |
|:--|:--|
| 토픽이 아예 안 보임 | `ros2 daemon stop && ros2 daemon start` 후 재확인 (discovery 캐시) |
| `/ouster/points` 없음 | 드라이버 켜졌나 확인 (`pgrep -af ouster`), 센서 HTTP API 응답 확인 (위 curl) |
| RViz에서 포인트 안 보임 | Reliability를 Best Effort로 변경했는지 확인 |
| 노드 출력이 전부 침묵 (드라이버는 10Hz 정상) | `scalar_field`와 드라이버 `point_type` 불일치 — xyzi 메시지엔 reflectivity가 없어 노드가 빈 클라우드 반환. `ros2 param get /ouster_cluster_node scalar_field`가 `intensity`인지 확인 |
| `/ouster/imu` 없음 | `proc_mask`에 IMU 포함해 **드라이버 재시작** (라이브 param set은 반영 안 됨) |
| 센서 curl 무응답 | 전원·이더넷 확인, `ip neigh show dev enx00051bd31031` 으로 ARP 확인 |
| 노드 rate < 10Hz | 노드 CPU 확인 — BEV 파라미터(cell_size 등) 과부하 여부 점검 |
| `/ouster/points`가 ~9Hz, 간헐적 200ms+ 구멍 (센서·네트워크는 정상) | DDS 유실 — 드라이버/노드/구독자 **전부** `FASTRTPS_DEFAULT_PROFILES_FILE`이 설정된 터미널에서 켰는지 확인 (`echo $FASTRTPS_DEFAULT_PROFILES_FILE`). 판정법: 구독자 2개를 동시에 붙여 서로 **다른** 프레임을 놓치면 DDS 문제 |

## GPU 프론트엔드 (2026-07-17) [Jetson — 반사판]

노드의 conv+cut → range/z 크롭 → BEV density 앞단이 CUDA로 융합 이식됨
(`use_gpu` 파라미터, **기본 켜짐**). 검출 결과는 CPU 경로와 동등
(포인트 순서 동일, density 값만 고정소수점이라 ~1e-6 상대 오차 —
test_gpu_frontend가 동등성을 검증). Orin Nano 실측: 노드 CPU 15.4% → 10.6%.

- 끄기/켜기(라이브 가능): `ros2 param set /ouster_cluster_node use_gpu false`
- GPU 켜면 timing_log의 `conv+cut` 항목이 프론트엔드 전체(GPU) 시간이고
  `prep`/`dens`는 0으로 찍힘
- `preprocess_voxel_leaf > 0`이면 GPU 미지원이라 자동으로 CPU 경로 사용
- CUDA 없는 머신에서는 CPU 전용으로 빌드됨 (CMake가 자동 감지)

## 런타임 파라미터 변경 예시 [Jetson — 반사판]

```bash
ros2 param set /ouster_cluster_node bev_density_cell_size 0.05
ros2 param set /ouster_cluster_node bev_seg_confirm_frames 3
ros2 param set /ouster_cluster_node track_vel_alpha 0.5
```

주의: 소수 파라미터는 `3`이 아니라 `3.0`으로 (타입 불일치로 거부됨).
런타임 변경은 노드 재시작 시 사라짐 — 확정된 값은 launch 파일에 반영할 것.

## 고도각 필터 (elevation filter) [Jetson — 반사판]

센서 펌웨어는 수직 빔을 못 끄므로 (지원 설정은 수평 `azimuth_window` 뿐)
노드 최앞단에서 광선 고도각 기준으로 자름. 기본 **켜짐**, 유지 대역 [−30°, +15°]
(하방 바닥 원뿔 −45~−30°, 상방 잡동사니 +15~+45° 제거).

```bash
ros2 param set /ouster_cluster_node elev_filter_enable false  # 끄기
ros2 param set /ouster_cluster_node elev_filter_enable true   # 켜기
ros2 param set /ouster_cluster_node elev_min_deg -45.0        # 대역 조정
ros2 param set /ouster_cluster_node elev_max_deg 15.0
```
