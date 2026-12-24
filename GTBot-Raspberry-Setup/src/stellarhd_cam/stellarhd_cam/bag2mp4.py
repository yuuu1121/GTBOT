#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rosbag 의 /stellarhd/image_raw/compressed (또는 image_raw) 를 mp4 로 변환.

  ros2 run stellarhd_cam bag2mp4 <bag 폴더> [출력.mp4] [--topic /stellarhd/image_raw/compressed] [--fps 30.16]

빠진 프레임은 stamp 간격으로 알아내 직전 프레임을 복제해 넣는다 (시간축이 안 밀리게). 빠진 번호를 끝에 출력.
"""
import argparse
import os

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import CompressedImage, Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('out', nargs='?')
    ap.add_argument('--topic', default='/stellarhd/image_raw/compressed')
    ap.add_argument('--fps', type=float, default=0.0, help='0 이면 stamp 간격 중앙값으로 추정')
    a = ap.parse_args()
    out = a.out or os.path.join(os.path.dirname(a.bag.rstrip('/')) or '.',
                                os.path.basename(a.bag.rstrip('/')) + '.mp4')
    r = SequentialReader()
    r.open(StorageOptions(uri=a.bag, storage_id=''), ConverterOptions('', ''))
    frames = []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic != a.topic:
            continue
        if topic.endswith('/compressed'):
            m = deserialize_message(data, CompressedImage)
            img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            m = deserialize_message(data, Image)
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
            if m.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        frames.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, img))
    if not frames:
        raise SystemExit(f'{a.topic} 메시지가 없음')
    frames.sort(key=lambda x: x[0])
    ts = np.array([t for t, _ in frames])
    period = 1.0 / a.fps if a.fps > 0 else float(np.median(np.diff(ts)))
    h, w = frames[0][1].shape[:2]
    vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), 1.0 / period, (w, h))
    if not vw.isOpened():
        raise SystemExit(f'출력 열기 실패: {out}')
    missing = []
    n = 0
    prev_k = -1
    for t, img in frames:
        k = int(round((t - ts[0]) / period))
        for gap in range(prev_k + 1, k):      # 빠진 프레임은 직전 프레임 복제
            vw.write(frames[n - 1][1] if n else img)
            missing.append(gap)
        vw.write(img)
        n += 1
        prev_k = k
    vw.release()
    print(f'{out}: {n}프레임 기록, {1 / period:.2f}fps, {w}x{h}, 빠진 프레임 {len(missing)}개 (복제로 채움): {missing}')


if __name__ == '__main__':
    main()
