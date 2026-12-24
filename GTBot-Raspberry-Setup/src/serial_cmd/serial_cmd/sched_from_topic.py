#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sched_from_topic: 카메라 노드를 못 고치는 경우(수중 로봇 등) 그 노드가 발행하는 토픽의 header.stamp 만으로
노출 시각표(ExposureSchedule) 와 프레임 밝기(FramePeak) 를 만든다. broadcast 의 cam/camcal 은 그대로 쓴다.

구독
  info_topic   (sensor_msgs/CameraInfo, 기본 /camera/camera_info)   stamp 만 씀. 작아서 네트워크 부담 없음
  image_topic  (sensor_msgs/CompressedImage, 기본 '' = 안 받음)      주면 밝기(FramePeak) 도 낸다
  info_topic 이 비어 있으면 image_topic 의 stamp 로 시각표를 만든다.
발행
  /stellarhd/exposure_sched, /stellarhd/frame_peak (이름은 파라미터로 바꿀 수 있음)

주의
  - 카메라가 달린 로봇과 이 노드가 도는 기계의 시계가 chrony 로 맞아 있어야 한다 (stamp 가 그 로봇 시계).
  - stamp 가 프레임마다 그 로봇에서 찍힌 것이어야 한다 (0 이거나 일정하면 쓸 수 없음 -> 로그에 경고).
  - 커널 타임스탬프보다 지터가 조금 크고 고정 지연이 있지만 피팅이 지터를 평균 내고 camcal 이 고정 지연을 흡수한다.
  - 네트워크에서 메시지가 빠지면 드롭으로 처리돼 프레임 번호를 건너뛰고 위상은 유지된다.
"""

import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
from serial_cmd_msgs.msg import ExposureSchedule, FramePeak

from serial_cmd.exposure_fit import ExposureFit, float_to_stamp


class SchedFromTopic(Node):

    def __init__(self):
        super().__init__('sched_from_topic')
        p = self.declare_parameter
        info_topic = p('info_topic', '/camera/camera_info').value
        image_topic = p('image_topic', '').value
        sched_topic = p('sched_topic', '/stellarhd/exposure_sched').value
        peak_topic = p('peak_topic', '/stellarhd/frame_peak').value
        self.fps = float(p('fps', 30.0).value)                 # 피팅 서기 전 기준값. 실제 주기는 피팅으로 구함
        fit_window = int(p('fit_window', 90).value)
        fit_min = int(p('fit_min', 30).value)
        max_residual_ms = float(p('max_residual_ms', 4.0).value)
        self.shutter_offset_ms = float(p('shutter_offset_ms', 0.0).value)
        sched_rate = float(p('sched_rate', 10.0).value)
        self.bright_threshold = int(p('bright_threshold', 128).value)
        self.reduce = int(p('decode_reduce', 2).value)        # 밝기 디코드 축소 배율 1|2|4|8

        self.fit = ExposureFit(fit_window, fit_min, max_residual_ms, 1.0 / self.fps)
        self.lock = threading.Lock()
        self.last_stamp = None
        self.count = 0
        self.bad_stamp = 0

        self.pub_sched = self.create_publisher(ExposureSchedule, sched_topic, 10)
        self.pub_peak = self.create_publisher(FramePeak, peak_topic, 30)
        self.use_info = bool(info_topic)
        if self.use_info:
            self.create_subscription(CameraInfo, info_topic, self.info_cb, qos_profile_sensor_data)
        if image_topic:
            self.create_subscription(CompressedImage, image_topic, self.image_cb, qos_profile_sensor_data)
        if not info_topic and not image_topic:
            raise RuntimeError('info_topic 또는 image_topic 중 하나는 있어야 함')
        self.create_timer(1.0 / sched_rate, self.publish_sched)
        self.create_timer(5.0, self.stats)
        self.get_logger().info(
            f'시각표 입력: {info_topic or image_topic} 의 header.stamp, 밝기: {image_topic or "안 함"}, '
            f'발행: {sched_topic}, {peak_topic}')

    def add_stamp(self, header):
        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        if t < 1e9 or (self.last_stamp is not None and t <= self.last_stamp):
            self.bad_stamp += 1
            self.get_logger().warn(
                f'stamp 가 이상함 ({t:.3f}, 이전 {self.last_stamp}): 카메라 노드가 프레임마다 시각을 찍는지 확인',
                throttle_duration_sec=5.0)
            return None
        self.last_stamp = t
        k, t_fit, dropped = self.fit.add(t + self.shutter_offset_ms / 1000.0)
        if dropped:
            self.get_logger().warn(f'프레임 {dropped}개 빠짐 (네트워크/카메라 드롭, 번호 건너뜀)',
                                   throttle_duration_sec=5.0)
        self.count += 1
        return k, t_fit

    def info_cb(self, msg):
        with self.lock:
            self.add_stamp(msg.header)

    def image_cb(self, msg):
        with self.lock:
            if self.use_info:
                # 시각표는 camera_info 가 담당. 같은 stamp 의 프레임 번호를 찾는다
                t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 + self.shutter_offset_ms / 1000.0
                s = self.fit.snapshot()
                if not s['valid']:
                    return
                k = int(round((t - s['t0']) / s['period']))
                t_fit = s['t0'] + k * s['period']
            else:
                r = self.add_stamp(msg.header)
                if r is None:
                    return
                k, t_fit = r
        flag = {1: cv2.IMREAD_GRAYSCALE, 2: cv2.IMREAD_REDUCED_GRAYSCALE_2,
                4: cv2.IMREAD_REDUCED_GRAYSCALE_4, 8: cv2.IMREAD_REDUCED_GRAYSCALE_8}.get(self.reduce, cv2.IMREAD_REDUCED_GRAYSCALE_2)
        gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
        if gray is None:
            return
        _, peak, _, loc = cv2.minMaxLoc(gray)
        pk = FramePeak()
        pk.stamp = float_to_stamp(t_fit)
        pk.frame_index = int(k)
        pk.peak = int(peak)
        scale = self.reduce * self.reduce
        pk.bright_count = int(np.count_nonzero(gray >= self.bright_threshold)) * scale if peak >= self.bright_threshold else 0
        pk.x, pk.y = int(loc[0]) * self.reduce, int(loc[1]) * self.reduce
        self.pub_peak.publish(pk)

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
        self.get_logger().info(
            f'~{self.count / 5.0:.1f} fps 수신, 시각표 {"OK" if s["valid"] else "준비중"}: '
            f'주기 {s["period"] * 1000:.3f}ms ({1 / s["period"]:.3f}fps), 잔차 {s["residual"] * 1000:.2f}ms, '
            f'표본 {s["count"]}, 누적 드롭 {s["drops"]}, 이상 stamp {self.bad_stamp}')
        self.count = 0


def main(args=None):
    rclpy.init(args=args)
    node = SchedFromTopic()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
