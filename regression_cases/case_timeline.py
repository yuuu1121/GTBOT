"""Per-scan timeline of a recorded case: what the detector published for each target slot, and how the robot moved.

    case_timeline.py <bag dir>
"""
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

WANT = ['/rosout', '/ouster/points', '/imu/data', '/rko_lio/odom'] + [
    '/step_block/agent_%d/%s' % (n, k) for n in (1, 2) for k in ('pose', 'pose_icp', 'pose_kf')]


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
reader.set_filter(rosbag2_py.StorageFilter(topics=WANT))

scans, gyro, odom, logs = [], [], [], []
poses = {}          # topic -> {scan stamp: (x, y, yaw)}
frame = {}
while reader.has_next():
    topic, raw, t_rec = reader.read_next()
    if topic == '/ouster/points':
        # only the header is needed: stamp is the first 8 bytes after the 4-byte CDR header
        sec = int.from_bytes(raw[4:8], 'little', signed=True)
        nsec = int.from_bytes(raw[8:12], 'little')
        scans.append(sec + nsec * 1e-9)
        continue
    m = deserialize_message(raw, get_message(types[topic]))
    if topic == '/rosout':
        if 'step_block' in m.name:
            logs.append((m.stamp.sec + m.stamp.nanosec * 1e-9, m.msg))
    elif topic == '/imu/data':
        gyro.append((stamp(m.header), m.angular_velocity.z))
    elif topic == '/rko_lio/odom':
        p = m.pose.pose
        odom.append((stamp(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
    else:
        p = m.pose if topic.endswith('/pose') else m.pose.pose
        poses.setdefault(topic, {})[round(stamp(m.header), 3)] = (p.position.x, p.position.y, yaw_of(p.orientation))
        frame[topic] = m.header.frame_id

t0 = scans[0]
print('frames of the poses:', sorted(set(frame.values())))
print('\n== detector log ==')
for t, text in logs:
    print('%6.2f  %s' % (t - t0, text[:150]))


def near(series, t, width=0.05):
    v = [x[1:] for x in series if abs(x[0] - t) <= width]
    return v


def cell(topic, t):
    p = poses.get(topic, {}).get(round(t, 3))
    return '      -      ' if p is None else '%+5.2f %+5.2f' % (p[0], p[1])


print('\n== per scan (x y in the pose frame; raw = detection, kf = filtered) ==')
print('   t   gyro_z   odom_yaw  odom_v |  A1 raw        A1 kf         |  A2 raw        A2 kf')
prev = None
for t in scans:
    g = near(gyro, t)
    gz = sum(v[0] for v in g) / len(g) * 180 / math.pi if g else float('nan')
    o = min(odom, key=lambda r: abs(r[0] - t)) if odom else None
    v = float('nan')
    if o and prev and o[0] > prev[0]:
        d = math.hypot(o[1] - prev[1], o[2] - prev[2]) / (o[0] - prev[0])
        fwd = (o[1] - prev[1]) * math.cos(o[3]) + (o[2] - prev[2]) * math.sin(o[3])
        v = math.copysign(d, fwd)
    print('%5.2f %+7.1f  %+8.1f  %+5.2f | %s  %s | %s  %s' % (
        t - t0, gz, o[3] * 180 / math.pi if o else float('nan'), v,
        cell('/step_block/agent_1/pose', t), cell('/step_block/agent_1/pose_kf', t),
        cell('/step_block/agent_2/pose', t), cell('/step_block/agent_2/pose_kf', t)))
    prev = o
