#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
stellarHD (Sonix) USB 카메라 -> ROS2.

발행
  /stellarhd/image_raw/compressed  sensor_msgs/CompressedImage (카메라의 MJPG 프레임 그대로, 재인코딩 없음)
  /stellarhd/image_raw             sensor_msgs/Image (bgr8)  publish_raw=true 일 때만 (1600x1200 은 한 장 5.7MB 라 기본 off)
  /stellarhd/camera_info           sensor_msgs/CameraInfo (크기만, 미보정)
  /stellarhd/frame_peak            serial_cmd_msgs/FramePeak  (프레임마다 최대 밝기)
  /stellarhd/exposure_sched        serial_cmd_msgs/ExposureSchedule (노출 시각표, sched_rate Hz)

처리 비용 (Pi 5, 1600x1200): 컬러 디코드 17ms + JPEG 재인코딩 14ms + mp4 인코딩 26ms 는 33ms 를 넘겨 프레임이
불규칙하게 버려진다. 그래서 카메라가 주는 MJPG 바이트를 그대로 발행/저장하고, 밝기는 1/2 크기 그레이 디코드(3ms) 로 잰다.

타임스탬프
  cap.read() 가 끝난 시각이 아니라 V4L2 커널 버퍼 타임스탬프(CLOCK_MONOTONIC) 를 wall-clock 으로 바꿔 쓴다.
  실제 셔터 순간과의 상수 차이는 shutter_offset_ms 로 보정한다 (broadcast 의 camcal 로 측정).

노출 시각표
  최근 fit_window 개 프레임의 (번호, 시각) 을 직선 피팅해 "기준 프레임 시각 + 주기" 를 발행한다.
  구독자는 k 번째 프레임 노출 시각 = frame_time + (k - frame_index) * period 로 1초쯤 뒤를 외삽한다.
  피팅은 매 프레임 새 실측으로 다시 하므로 외삽 오차가 누적되지 않는다.

영상 저장
  record=true 면 MJPG 프레임을 그대로 AVI(MJPEG) 에 쓴다 (CPU 거의 안 씀, 한 장도 안 빠짐).
  VLC / Windows / OpenCV 에서 바로 열린다. 2GB 를 넘기 전에 파일을 자동으로 나눈다.
"""

import os
import struct
import threading
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Image, CompressedImage, CameraInfo
from serial_cmd_msgs.msg import ExposureSchedule, FramePeak
from serial_cmd.exposure_fit import ExposureFit, float_to_stamp

DEFAULT_DEV = ('/dev/v4l/by-id/'
               'usb-Sonix_Technology_Co.__Ltd._stellarHD_Leader_DWE-0002-video-index0')


class MjpegAviWriter:
    """MJPG 프레임 바이트를 재인코딩 없이 AVI 로 쓴다 (OpenCV VideoWriter 는 재인코딩해서 느림)."""

    MAX_BYTES = 1_900_000_000      # AVI 1.0 한계(2GB) 전에 파일을 나눈다

    def __init__(self, path, width, height, fps):
        self.path, self.w, self.h, self.fps = path, width, height, fps
        self.f = open(path, 'wb')
        self.index = []           # (movi 'LIST' 기준 오프셋, 크기)
        self.count = 0
        self.max_size = 0
        self._write_header(0, 0)
        self.movi_list_pos = self.f.tell()
        self.f.write(b'LIST' + struct.pack('<I', 0) + b'movi')

    def _write_header(self, frames, max_size):
        f = self.f
        f.seek(0)
        rate, scale = int(round(self.fps * 1000)), 1000
        us_per_frame = int(round(1e6 / self.fps))
        avih = struct.pack('<IIIIIIIIIIIIII', us_per_frame, int(max_size * self.fps), 0, 0x10,
                           frames, 0, 1, max_size, self.w, self.h, 0, 0, 0, 0)
        strh = (b'vids' + b'MJPG' + struct.pack('<IHHIIIIIIII', 0, 0, 0, 0, scale, rate, 0, frames,
                                                max_size, 0xFFFFFFFF, 0) + struct.pack('<hhhh', 0, 0, self.w, self.h))
        strf = struct.pack('<IiiHHIIiiII', 40, self.w, self.h, 1, 24, 0x47504A4D, self.w * self.h * 3, 0, 0, 0, 0)
        strl = b'LIST' + struct.pack('<I', 4 + 8 + len(strh) + 8 + len(strf)) + b'strl' + \
            b'strh' + struct.pack('<I', len(strh)) + strh + b'strf' + struct.pack('<I', len(strf)) + strf
        hdrl = b'LIST' + struct.pack('<I', 4 + 8 + len(avih) + len(strl)) + b'hdrl' + \
            b'avih' + struct.pack('<I', len(avih)) + avih + strl
        f.write(b'RIFF' + struct.pack('<I', 0) + b'AVI ' + hdrl)

    def write(self, data):
        size = len(data)
        pos = self.f.tell() - self.movi_list_pos
        self.f.write(b'00dc' + struct.pack('<I', size) + data)
        if size & 1:
            self.f.write(b'\0')
        self.index.append((pos, size))
        self.count += 1
        self.max_size = max(self.max_size, size)
        return self.f.tell() > self.MAX_BYTES

    def close(self):
        f = self.f
        movi_end = f.tell()
        f.write(b'idx1' + struct.pack('<I', 16 * len(self.index)))
        for pos, size in self.index:
            f.write(b'00dc' + struct.pack('<III', 0x10, pos, size))
        riff_end = f.tell()
        f.seek(self.movi_list_pos + 4)
        f.write(struct.pack('<I', movi_end - self.movi_list_pos - 8))
        f.seek(4)
        f.write(struct.pack('<I', riff_end - 8))
        self._write_header(self.count, self.max_size)
        f.close()
        return self.count


class StellarHDCamera(Node):

    def __init__(self):
        super().__init__('stellarhd_camera')
        p = self.declare_parameter
        dev = p('device', DEFAULT_DEV).value
        width = int(p('width', 1600).value)
        height = int(p('height', 1200).value)
        self.fps = int(p('fps', 30).value)
        auto_exposure = int(p('auto_exposure', 1).value)     # 1 = V4L2_EXPOSURE_MANUAL
        exposure = int(p('exposure', 1).value)               # 100us 단위
        brightness = int(p('brightness', -64).value)
        contrast = int(p('contrast', 64).value)
        gain = int(p('gain', 0).value)
        self.frame_id = p('frame_id', 'stellarhd_link').value
        self.publish_raw = bool(p('publish_raw', False).value)
        fit_window = int(p('fit_window', 90).value)
        fit_min = int(p('fit_min', 30).value)
        max_residual_ms = float(p('max_residual_ms', 4.0).value)
        self.shutter_offset_ms = float(p('shutter_offset_ms', 0.0).value)
        sched_rate = float(p('sched_rate', 10.0).value)
        self.bright_threshold = int(p('bright_threshold', 128).value)
        self.record_dir = os.path.expanduser(p('record_dir', '~/videos').value)

        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'카메라 열기 실패: {dev}')

        # 순서가 중요: FOURCC/크기/fps 먼저, 수동 노출 켠 뒤 노출값
        settings = [
            ('FOURCC MJPG', cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG')),
            ('width', cv2.CAP_PROP_FRAME_WIDTH, width),
            ('height', cv2.CAP_PROP_FRAME_HEIGHT, height),
            ('fps', cv2.CAP_PROP_FPS, self.fps),
            ('auto_exposure', cv2.CAP_PROP_AUTO_EXPOSURE, auto_exposure),
            ('exposure', cv2.CAP_PROP_EXPOSURE, exposure),
            ('brightness', cv2.CAP_PROP_BRIGHTNESS, brightness),
            ('contrast', cv2.CAP_PROP_CONTRAST, contrast),
            ('gain', cv2.CAP_PROP_GAIN, gain),
            ('convert_rgb off (MJPG 그대로 받기)', cv2.CAP_PROP_CONVERT_RGB, 0),
        ]
        for name, prop, val in settings:
            ok = self.cap.set(prop, val)
            (self.get_logger().info if ok else self.get_logger().warn)(f'set {name}={val} -> {ok}')
        g = self.cap.get
        self.width, self.height = int(g(cv2.CAP_PROP_FRAME_WIDTH)), int(g(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(
            'readback: %dx%d @ %.1f fps auto_exp=%g exp=%g bri=%g con=%g gain=%g' % (
                self.width, self.height, g(cv2.CAP_PROP_FPS),
                g(cv2.CAP_PROP_AUTO_EXPOSURE), g(cv2.CAP_PROP_EXPOSURE), g(cv2.CAP_PROP_BRIGHTNESS),
                g(cv2.CAP_PROP_CONTRAST), g(cv2.CAP_PROP_GAIN)))
        if (self.width, self.height) != (width, height):
            self.get_logger().warn(f'요청 {width}x{height} 가 지원되지 않아 {self.width}x{self.height} 로 열림')

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub_raw = self.create_publisher(Image, '/stellarhd/image_raw', qos)
        self.pub_comp = self.create_publisher(CompressedImage, '/stellarhd/image_raw/compressed', qos)
        self.pub_info = self.create_publisher(CameraInfo, '/stellarhd/camera_info', qos)
        self.pub_peak = self.create_publisher(FramePeak, '/stellarhd/frame_peak', 30)
        self.pub_sched = self.create_publisher(ExposureSchedule, '/stellarhd/exposure_sched', 10)

        self.fit = ExposureFit(fit_window, fit_min, max_residual_ms, 1.0 / self.fps)
        self.count = 0
        self.busy_ms = 0.0
        self.writer = None
        self.writer_lock = threading.Lock()
        self.record_count = 0
        self.record_path = ''
        self.add_on_set_parameters_callback(self.on_params)
        if bool(p('record', False).value):
            self.start_record()

        self.running = True
        self.thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.thread.start()
        self.create_timer(1.0 / sched_rate, self.publish_sched)
        self.create_timer(5.0, self.stats)

    # ---------- 캡처 ----------

    def capture_loop(self):
        while self.running and rclpy.ok():
            ok, buf = self.cap.read()
            if not ok or buf is None:
                self.get_logger().warn('프레임 읽기 실패', throttle_duration_sec=2.0)
                time.sleep(0.01)
                continue
            # V4L2 버퍼 타임스탬프(CLOCK_MONOTONIC, ms) -> wall-clock
            ts_mono = self.cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
            mono_to_wall = time.time() - time.monotonic()
            t_frame = ts_mono + mono_to_wall + self.shutter_offset_ms / 1000.0
            k, t_fit, dropped = self.fit.add(t_frame)
            if dropped:
                self.get_logger().warn(f'프레임 {dropped}개 드롭 (번호 건너뜀, 위상 유지)',
                                       throttle_duration_sec=2.0)
            t_start = time.monotonic()
            jpeg = buf.reshape(-1)
            try:
                self.write_frame(jpeg)
                self.publish_frame(jpeg, k, t_fit)
            except Exception as e:   # 한 프레임의 오류가 캡처 스레드를 죽이지 않도록
                self.get_logger().error(f'프레임 발행 오류: {e!r}', throttle_duration_sec=2.0)
                continue
            self.busy_ms = 0.9 * self.busy_ms + 0.1 * (time.monotonic() - t_start) * 1000.0
            self.count += 1

    def publish_frame(self, jpeg, k, t):
        stamp = float_to_stamp(t)
        c = CompressedImage()
        c.header.stamp = stamp
        c.header.frame_id = self.frame_id
        c.format = 'jpeg'
        c.data = jpeg.tobytes()
        self.pub_comp.publish(c)

        if self.publish_raw:
            img = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
            if img is not None:
                msg = Image()
                msg.header = c.header
                msg.height, msg.width = img.shape[:2]
                msg.encoding = 'bgr8'
                msg.is_bigendian = 0
                msg.step = img.shape[1] * 3
                msg.data = img.tobytes()
                self.pub_raw.publish(msg)

        info = CameraInfo()
        info.header = c.header
        info.height, info.width = self.height, self.width
        self.pub_info.publish(info)

        # 밝기: 1/2 크기 그레이 디코드 (1600x1200 에서 3ms). 좌표/화소수는 원본 크기로 환산
        gray = cv2.imdecode(jpeg, cv2.IMREAD_REDUCED_GRAYSCALE_2)
        if gray is None:
            return
        _, peak, _, loc = cv2.minMaxLoc(gray)
        pk = FramePeak()
        pk.stamp = stamp
        pk.frame_index = int(k)
        pk.peak = int(peak)
        pk.bright_count = int(np.count_nonzero(gray >= self.bright_threshold)) * 4 if peak >= self.bright_threshold else 0
        pk.x, pk.y = int(loc[0]) * 2, int(loc[1]) * 2
        self.pub_peak.publish(pk)

    # ---------- 영상 저장 ----------

    def on_params(self, params):
        for prm in params:
            if prm.name == 'record' and prm.type_ == Parameter.Type.BOOL:
                if prm.value:
                    self.start_record()
                else:
                    self.stop_record()
        return SetParametersResult(successful=True)

    def _new_writer(self):
        os.makedirs(self.record_dir, exist_ok=True)
        path = os.path.join(self.record_dir, datetime.now().strftime('stellarhd_%Y%m%d_%H%M%S') + '.avi')
        s = self.fit.snapshot()
        fps = 1.0 / s['period'] if s['valid'] else float(self.fps)
        return MjpegAviWriter(path, self.width, self.height, fps), path, fps

    def start_record(self):
        if self.writer is not None:
            return
        try:
            writer, path, fps = self._new_writer()
        except OSError as e:
            self.get_logger().error(f'영상 파일 열기 실패: {e}')
            return
        with self.writer_lock:
            self.writer, self.record_path, self.record_count = writer, path, 0
        self.get_logger().info(f'녹화 시작: {path} ({self.width}x{self.height} @ {fps:.2f}fps, MJPEG 그대로 저장)')

    def stop_record(self):
        with self.writer_lock:
            if self.writer is None:
                return
            n = self.writer.close()
            self.writer = None
            path = self.record_path
        self.get_logger().info(f'녹화 종료: {path} ({n}프레임)')

    def write_frame(self, jpeg):
        with self.writer_lock:
            if self.writer is None:
                return
            full = self.writer.write(jpeg.tobytes())
            self.record_count += 1
            if full:    # 2GB 전에 파일을 나눈다
                n = self.writer.close()
                self.get_logger().info(f'녹화 파일 나눔: {self.record_path} ({n}프레임)')
                self.writer, self.record_path, _ = self._new_writer()

    # ---------- 노출 시각표 ----------

    def publish_sched(self):
        s = self.fit.snapshot()
        msg = ExposureSchedule()
        msg.stamp = float_to_stamp(time.time())
        msg.frame_index = max(0, int(s['k']))
        msg.frame_time = float_to_stamp(s['t0'] + s['k'] * s['period'] if s['valid'] else 0.0)
        msg.period = float(s['period'])
        msg.shutter_offset_ms = self.shutter_offset_ms
        msg.residual_ms = s['residual'] * 1000.0
        msg.fit_count = int(s['count'])
        msg.valid = bool(s['valid'])
        self.pub_sched.publish(msg)

    def stats(self):
        s = self.fit.snapshot()
        rec = f', 녹화중 {self.record_count}프레임' if self.writer is not None else ''
        self.get_logger().info(
            f'~{self.count / 5.0:.1f} fps 발행 (프레임당 처리 {self.busy_ms:.1f}ms), '
            f'시각표 {"OK" if s["valid"] else "준비중"}: '
            f'주기 {s["period"] * 1000:.3f}ms ({1 / s["period"]:.3f}fps), 잔차 {s["residual"] * 1000:.2f}ms, '
            f'표본 {s["count"]}, 누적 드롭 {s["drops"]}{rec}')
        self.count = 0

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.stop_record()
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StellarHDCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
