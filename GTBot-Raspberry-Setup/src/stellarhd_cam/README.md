# stellarhd_cam

stellarHD (Sonix, `/dev/video0`) USB 카메라를 ROS2 로 발행하고, 마커 발광 동기용 **노출 시각표** 를 함께 발행한다.

```bash
ros2 launch stellarhd_cam camera.launch.py
```

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/stellarhd/image_raw/compressed` | sensor_msgs/CompressedImage | 카메라 MJPG 프레임 그대로 (재인코딩 없음, 한 장 ~100KB). rviz2 는 이 토픽을 보세요 (Reliability Best Effort) |
| `/stellarhd/image_raw` | sensor_msgs/Image (bgr8) | `publish_raw: true` 일 때만. 1600x1200 은 한 장 5.7MB 라 best_effort 로는 자주 빠짐 |
| `/stellarhd/camera_info` | sensor_msgs/CameraInfo | 크기만 (미보정) |
| `/stellarhd/frame_peak` | serial_cmd_msgs/FramePeak | 프레임마다 최대 밝기와 위치, 프레임 번호 |
| `/stellarhd/exposure_sched` | serial_cmd_msgs/ExposureSchedule | 노출 시각표 (10Hz): 기준 프레임 번호/시각, 주기, 잔차 |

## 카메라 설정 (config/camera_params.yaml)

1600x1200 MJPG 30fps, 수동 노출 1 (0.1ms), brightness -64, contrast 64, gain 0. OpenCV `set()` 결과가 로그에 True/False 로 찍힌다.

Pi 5 에서 1600x1200 을 30fps 로 받으려면 프레임당 처리가 33ms 안에 끝나야 한다 (컬러 디코드 17ms, JPEG 재인코딩 14ms,
mp4 인코딩 26ms 는 못 맞춰 프레임이 불규칙하게 버려진다). 그래서 MJPG 바이트를 그대로 발행/저장하고 밝기만 1/2 크기
그레이 디코드(3ms) 로 잰다. 실측 프레임당 처리 6ms. 로그의 `프레임당 처리 Nms` 가 30 을 넘으면 뭔가 잘못된 것.

## 영상 저장

```bash
ros2 param set /stellarhd_camera record true     # ~/videos/stellarhd_YYYYmmdd_HHMMSS.avi 시작
ros2 param set /stellarhd_camera record false    # 종료 (로그에 프레임 수)
```

캡처 스레드가 카메라 MJPG 프레임을 재인코딩 없이 AVI(MJPEG) 에 바로 쓰므로 토픽/rosbag 과 달리 프레임이 안 빠진다
(5초 테스트 208/208). VLC, Windows, OpenCV 에서 열린다. 2GB 전에 파일이 자동으로 나뉜다. launch 때부터 켜려면 yaml `record: true`.

이미 찍은 rosbag 은 `ros2 run stellarhd_cam bag2mp4 <백폴더> [출력.mp4]` 로 변환한다 (compressed 토픽 사용,
빠진 프레임은 직전 프레임 복제로 채워 시간축 유지).

## 타임스탬프와 노출 시각표

- `header.stamp` 는 `cap.read()` 리턴 시각이 아니라 **V4L2 커널 버퍼 타임스탬프** (read 리턴은 17ms 늦고 ±2ms 흔들림,
  커널 값은 ±1.15ms). `shutter_offset_ms` 로 실제 셔터 순간과의 상수 차를 보정할 수 있다 (serial_cmd `camcal` 결과,
  2026-10-25 실측 -1.0ms. 단 serial_cmd 쪽 `cam_shutter_offset_ms` 에 넣는 것으로 충분하므로 여기는 0 으로 둬도 됨).
- 최근 `fit_window`(90) 프레임을 직선 피팅해 `frame_time + (k - frame_index) * period` 로 k 번째 프레임 셔터 시각을
  외삽할 수 있게 한다. 실측 주기 33.16ms (30fps 설정이지만 30.000 이 아님). 1초 외삽 오차 std 0.12ms, 최대 0.33ms.
- 프레임이 드롭되면 번호를 건너뛰어 세어 위상을 지키고, 잔차가 `max_residual_ms` 를 넘으면(USB 튐) 표본을 버리고
  다시 모은다 (`valid=false`, 구독자는 그동안 발광을 건너뜀).


카메라를 다른 기계에서 켜는 경우는 serial_cmd 의 `sched_from_topic` 을 쓴다 (serial_cmd README).
