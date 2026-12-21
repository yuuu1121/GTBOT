#!/usr/bin/env python3
"""Web view of the robot, served from the robot itself.

One ROS node that subscribes to the small result topics and pushes them to browsers over a
WebSocket. Open http://<robot ip>:<port>/ on any device on the same network.

Wire format (server -> browser)
  text frames, JSON with a "t" field:
    pose    final KF pose of one step block: slot (which target, 0..max_targets-1), x y z [m],
            roll pitch yaw [deg], range [m], sx sy [m] syaw [deg] (1-sigma),
            age_ms (robot clock now - sensor stamp)
    twist   KF velocity of one target: slot, vx vy [m/s], w [deg/s]
    level   lidar tilt from its IMU: roll pitch [deg], valid
    slam    pose of the robot itself from the lidar-inertial odometry (rko_lio, /rko_lio/odom), in the frame
            fixed where the odometry started: x y z [m], roll pitch yaw [deg], stamp
    slots   where the formation controller wants each agent (gtbot_formation), relative to the lidar:
            xy [[x, y], ...] [m], agent 1 first
    ests    where the formation controller sees each agent (its state_est), relative to the lidar:
            list [[x, y, valid], ...], agent 1 first
    status  once a second: topic rates, which nodes are alive, clock sync, point counts,
            agents (other robots, alive while their /<agent>/imu/data_filtered arrives)
  binary frames, one point cloud each:
    uint8 kind (1 tape, 2 lower, 3 upper, 4 edges, 5 overview), uint8 flags (bit 0: intensity follows,
    bit 1: points are in the odometry's fixed frame, not relative to the lidar),
    uint16 unit_mm (millimetres per count), uint32 n, then n * 3 int16 (x y z),
    then n uint8 intensity when has_intensity is 1.

    procs   state of the programs this server can start (see below)
    note    one line to show the user (why a command was refused, ...)

If a browser is slower than the data, the newest frame of each kind replaces the one still
waiting, so a slow link shows fresh data at a lower rate instead of falling behind.

Browser -> server (text frames, JSON): {"cmd": "start" | "stop", "name": "driver" | "detector" | "imu" | "gnss" | "slam"}
and {"cmd": "start_all" | "stop_all"}. Only these fixed programs can be started; the browser
never supplies a command line.

Lifetime: the started programs are stopped whenever the server exits. The server itself exits
once the last browser has been gone for `viewer_timeout_s` (page closed, Wi-Fi gone, laptop
asleep), so closing the page shuts everything down. The short wait lets a page reload or a
brief Wi-Fi hiccup reconnect. Before the first browser connects the server just waits.
"""
import collections
import ctypes
import json
import math
import os
import re
import signal
import socket
import struct
import subprocess
import threading
import time

import numpy as np
import rclpy
import tornado.ioloop
import tornado.web
import tornado.websocket
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (PoseStamped, PoseWithCovarianceStamped,
                               TwistWithCovarianceStamped, Vector3Stamped)
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Float64MultiArray

KIND = {'tape': 1, 'lower': 2, 'upper': 3, 'edges': 4, 'overview': 5}
# kind -> (millimetres per int16 count, send intensity). int16 at 1 mm covers +-32 m, plenty for
# the target (searched within 4 m); the overview uses 1 cm so it covers +-327 m.
ENCODING = {'tape': (1, False), 'lower': (1, False), 'upper': (1, False), 'edges': (1, False),
            'overview': (10, True)}
WATCHED_NODES = ('os_driver', 'step_block_node', 'cloud_overview_node', 'hwt9053_node', 'gnss_node',
                 'rko_lio_online_node')
RATE_WINDOW_S = 2.0


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def euler_deg(q):
    """Quaternion -> roll, pitch, yaw [deg], ZYX order (the order step_block_node builds it in)."""
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def cloud_arrays(msg):
    """PointCloud2 -> (xyz float32 [n,3], intensity float32 [n] or None). Drops non-finite points."""
    offsets = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    if n == 0 or not all(k in offsets for k in 'xyz'):
        return np.zeros((0, 3), np.float32), None
    names, formats, offs = ['x', 'y', 'z'], ['<f4'] * 3, [offsets['x'], offsets['y'], offsets['z']]
    if 'intensity' in offsets:
        names.append('intensity'); formats.append('<f4'); offs.append(offsets['intensity'])
    dtype = np.dtype({'names': names, 'formats': formats, 'offsets': offs, 'itemsize': msg.point_step})
    a = np.frombuffer(bytes(msg.data), dtype=dtype, count=n)
    xyz = np.stack([a['x'], a['y'], a['z']], axis=1)
    ok = np.isfinite(xyz).all(axis=1)
    return xyz[ok], (a['intensity'][ok] if 'intensity' in offsets else None)


def encode_cloud(kind, xyz, intensity, fixed_frame=False):
    unit_mm, with_intensity = ENCODING[kind]
    q = np.clip(np.rint(xyz * (1000.0 / unit_mm)), -32767, 32767).astype('<i2')
    send_i = with_intensity and intensity is not None
    out = struct.pack('<BBHI', KIND[kind], (1 if send_i else 0) | (2 if fixed_frame else 0), unit_mm, len(q)) + q.tobytes()
    if send_i:
        out += np.clip(intensity, 0, 255).astype(np.uint8).tobytes()
    return out


def chrony_status():
    """Clock sync as chrony sees it. Empty dict when chrony is not installed or not answering."""
    try:
        text = subprocess.run(['chronyc', 'tracking'], capture_output=True, text=True, timeout=2).stdout
    except (OSError, subprocess.TimeoutExpired):
        return {}
    raw = dict((k.strip(), v.strip()) for k, _, v in (line.partition(':') for line in text.splitlines()))
    if 'Leap status' not in raw:
        return {}
    m = re.match(r'([+-]?\d+(?:\.\d+)?)\s*seconds', raw.get('Last offset', ''))
    ref = re.search(r'\((.*)\)', raw.get('Reference ID', ''))
    return {'leap': raw['Leap status'], 'offset_ms': float(m.group(1)) * 1000 if m else None,
            'server': ref.group(1) if ref else '', 'stratum': raw.get('Stratum', '')}


ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')
STOP_INT_S, STOP_TERM_S = 8.0, 3.0      # SIGINT, then SIGTERM after 8 s, then SIGKILL after 3 s more
# The record button: every topic for some seconds into <workspace>/regression_cases (see record_case.py).
RECORD_CMD = [os.path.join(os.path.dirname(os.path.realpath(__file__)), 'record_case.py')]


def _die_with_parent():
    """Runs in the child before exec: if this server is killed outright (kill -9, crash), the
    kernel sends the child SIGINT, so a launched program never outlives the server."""
    ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGINT)     # 1 = PR_SET_PDEATHSIG


class Proc:
    """One program the page can start and stop: a `ros2 launch` in its own process group."""

    def __init__(self, name, label, cmd, node_name):
        self.name, self.label, self.cmd, self.node_name = name, label, cmd, node_name
        self.proc = None
        self.stopping = False
        self.asked_to_stop = False
        self.exit_code = None
        self.log = collections.deque(maxlen=200)
        self.lock = threading.Lock()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        with self.lock:
            if self.running():
                return
            self.log.clear()
            self.exit_code, self.stopping, self.asked_to_stop = None, False, False
            # Own session: one signal to the group reaches ros2 launch and every node under it.
            self.proc = subprocess.Popen(self.cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, start_new_session=True,
                                         preexec_fn=_die_with_parent, universal_newlines=True, errors='replace')
            threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()

    def _read(self, proc):
        for line in proc.stdout:
            self.log.append(ANSI.sub('', line.rstrip())[:300])
        proc.wait()
        self.exit_code = proc.returncode

    def _signal(self, sig):
        try:
            os.killpg(self.proc.pid, sig)      # pid == pgid because of start_new_session
        except (ProcessLookupError, PermissionError):
            pass

    def stop(self, wait=False):
        """Ask the program to stop (SIGINT, like Ctrl+C) and escalate if it does not."""
        with self.lock:
            if not self.running() or self.stopping:
                return
            self.stopping = self.asked_to_stop = True
        t = threading.Thread(target=self._stop, daemon=True)
        t.start()
        if wait:
            t.join()

    def _stop(self):
        proc = self.proc
        for sig, patience in ((signal.SIGINT, STOP_INT_S), (signal.SIGTERM, STOP_TERM_S), (signal.SIGKILL, 2.0)):
            self._signal(sig)
            try:
                proc.wait(timeout=patience)
                break
            except subprocess.TimeoutExpired:
                continue
        # ros2 launch is gone, but a node that ignores SIGINT/SIGTERM (os_driver can hang in its
        # shutdown) would live on in the group, keep the sensor and show up as "external".
        self._signal(signal.SIGKILL)
        self.stopping = False

    def state(self, alive_nodes):
        """running: started here and its node answers. starting: started, node not up yet.
        external: the node is up but someone else (a terminal) started it, so it cannot be stopped here."""
        if self.running():
            st = 'stopping' if self.stopping else ('running' if self.node_name in alive_nodes else 'starting')
        elif self.node_name in alive_nodes:
            st = 'external'
        else:
            st = 'stopped'
        # failed: it ended by itself with an error (not because it was asked to stop).
        failed = st == 'stopped' and not self.asked_to_stop and self.exit_code not in (None, 0)
        return {'name': self.name, 'label': self.label, 'state': st, 'exit_code': self.exit_code, 'failed': failed,
                'log': list(self.log)[-12:]}


class Hub:
    """Fan-out to all browsers. broadcast() may be called from any thread."""

    def __init__(self):
        self.loop = tornado.ioloop.IOLoop.current()
        self.clients = set()
        self.last = {}          # key -> last frame, replayed to a browser that connects later
        self.procs = collections.OrderedDict()
        # Not in self.procs: the "start all" and "stop all" buttons must not touch a recording.
        self.recorder = Proc('record', '테스트케이스 녹화', RECORD_CMD, 'rosbag2_recorder')
        self.alive_nodes = set()            # written by the ROS thread once a second
        self.viewer_timeout_s = 3.0
        self.no_viewer_since = time.monotonic()
        self.had_viewer = False             # never exit before anyone has opened the page
        self.procs_sent_at = 0.0

    def add_proc(self, proc):
        self.procs[proc.name] = proc

    def send_procs(self):
        """Call on the tornado loop."""
        left = None
        if not self.clients and self.had_viewer and self.viewer_timeout_s > 0:
            left = max(0.0, self.viewer_timeout_s - (time.monotonic() - self.no_viewer_since))
        self._send_all('procs', json.dumps({'t': 'procs', 'timeout_s': self.viewer_timeout_s, 'stop_in_s': left,
                                            'record': self.recorder.state(self.alive_nodes),
                                            'list': [p.state(self.alive_nodes) for p in self.procs.values()]}), False)

    def command(self, client, msg):
        """A request from a browser. Only the fixed programs in self.procs can be touched."""
        cmd, names = msg.get('cmd'), [msg.get('name')]
        if cmd == 'record':
            # record_case.py checks both values: it clamps the seconds and cuts the scene words down to
            # letters, digits, Hangul and . _ - for the folder name. '--' keeps words that start with '-'
            # from being read as its options.
            if not self.recorder.running() and self.recorder.node_name in self.alive_nodes:
                client.note('%s: 이미 다른 곳(터미널)에서 녹화 중입니다.' % self.recorder.label)
            elif not self.recorder.running():
                self.recorder.cmd = RECORD_CMD + ['--seconds', str(msg.get('seconds', 10))[:20], '--',
                                                  str(msg.get('scene') or '')[:200]]
                try:
                    self.recorder.start()
                except (OSError, ValueError) as e:      # ValueError: a NUL character in the words
                    client.note('테스트케이스 녹화 실행 실패: %s' % e)
            self.send_procs()
            return
        if cmd in ('start_all', 'stop_all'):
            cmd, names = cmd[:-4], list(self.procs)
        if cmd not in ('start', 'stop') or any(n not in self.procs for n in names):
            return
        for p in (self.procs[n] for n in names):
            if cmd == 'stop':
                if p.running():
                    p.stop()
                elif p.node_name in self.alive_nodes:
                    client.note('%s: 터미널에서 켠 것이라 여기서 끌 수 없습니다. 그 터미널에서 Ctrl+C 하세요.' % p.label)
            elif p.running():
                pass
            elif p.node_name in self.alive_nodes:
                client.note('%s: 이미 다른 곳(터미널)에서 켜져 있습니다.' % p.label)
            else:
                try:
                    p.start()
                except OSError as e:
                    client.note('%s 실행 실패: %s' % (p.label, e))
        self.send_procs()

    def watch_viewers(self):
        """Several times a second on the tornado loop: when the last browser has been gone for
        viewer_timeout_s, leave the loop; main() then stops the started programs and exits."""
        now = time.monotonic()
        if self.clients:
            self.no_viewer_since, self.had_viewer = now, True
        elif self.had_viewer and self.viewer_timeout_s > 0 and now - self.no_viewer_since > self.viewer_timeout_s:
            print('[gtbot_web] no browser for %.1f s: shutting down' % self.viewer_timeout_s, flush=True)
            self.loop.stop()
            return
        if now - self.procs_sent_at >= 1.0:
            self.procs_sent_at = now
            self.send_procs()

    def stop_all(self, wait=True):
        procs = [p for p in [*self.procs.values(), self.recorder] if p.running()]
        for p in procs:
            p.stop()
        if wait:
            deadline = time.monotonic() + STOP_INT_S + STOP_TERM_S + 2.0
            while any(p.running() for p in procs) and time.monotonic() < deadline:
                time.sleep(0.1)

    def broadcast(self, key, data, binary=False):
        self.loop.add_callback(self._send_all, key, data, binary)

    def _send_all(self, key, data, binary):
        self.last[key] = (data, binary)
        for c in list(self.clients):
            c.offer(key, data, binary)


class Feed(tornado.websocket.WebSocketHandler):
    def initialize(self, hub):
        self.hub = hub
        self.sending = set()    # keys with a frame still being written to this browser
        self.waiting = {}       # key -> newest frame that arrived meanwhile

    def check_origin(self, origin):
        return True             # the page is opened by IP address, so there is no fixed origin to compare

    def open(self):
        self.set_nodelay(True)
        self.hub.clients.add(self)
        for key, (data, binary) in list(self.hub.last.items()):
            self.offer(key, data, binary)

    def on_close(self):
        self.hub.clients.discard(self)

    def on_message(self, message):
        try:
            msg = json.loads(message)
        except (TypeError, ValueError):
            return
        if isinstance(msg, dict):
            self.hub.command(self, msg)

    def note(self, text):
        try:
            self.write_message(json.dumps({'t': 'note', 'text': text}))
        except tornado.websocket.WebSocketClosedError:
            pass

    def offer(self, key, data, binary):
        if key in self.sending:
            self.waiting[key] = (data, binary)      # replaces an older waiting frame
            return
        try:
            fut = self.write_message(data, binary=binary)
        except tornado.websocket.WebSocketClosedError:
            return
        self.sending.add(key)
        self.hub.loop.add_future(fut, lambda f, k=key: self._sent(k, f))

    def _sent(self, key, fut):
        self.sending.discard(key)
        if fut.exception() is not None:
            return                                  # closed while writing
        nxt = self.waiting.pop(key, None)
        if nxt is not None:
            self.offer(key, *nxt)


class Static(tornado.web.StaticFileHandler):
    def set_extra_headers(self, path):
        self.set_header('Cache-Control', 'no-cache')    # a rebuilt page shows up on reload


class WebNode(Node):
    def __init__(self, hub):
        super().__init__('gtbot_web')
        self.hub = hub
        self.port = self.declare_parameter('port', 8080).value
        self.address = self.declare_parameter('address', '0.0.0.0').value
        self.pose_stale_s = self.declare_parameter('pose_stale_s', 0.5).value
        # The server (and with it everything started from the page) shuts down after this long
        # without any browser connected, once one has been connected. 0: never.
        hub.viewer_timeout_s = float(self.declare_parameter('viewer_timeout_s', 3.0).value)
        self.times = collections.defaultdict(lambda: collections.deque(maxlen=64))
        self.counts = {}
        self.pose_age_ms = None
        # step_block_node publishes each tracked target on /step_block/agent_<slot>/...; this must
        # be at least its max_targets.
        self.max_targets = int(self.declare_parameter('max_targets', 4).value)
        self.lidar_to_robot_180 = bool(self.declare_parameter('lidar_to_robot_180', True).value)
        self.pose_xy = {}       # slot -> (x, y) of the last KF pose
        # Target points farther than this from every tracked target are not shown [m]. 0: show all.
        self.target_cloud_gate_m = float(self.declare_parameter('target_cloud_gate_m', 0.4).value)
        self.chrony = {}
        self.chrony_at = 0.0

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        for slot in range(self.max_targets):
            base = '/step_block/agent_%d/' % (slot + 1)      # the detector numbers agents from 1
            self.create_subscription(PoseWithCovarianceStamped, base + 'pose_kf',
                                     lambda m, s=slot: self.on_pose(s, m), reliable)
            self.create_subscription(TwistWithCovarianceStamped, base + 'twist_kf',
                                     lambda m, s=slot: self.on_twist(s, m), reliable)
            self.create_subscription(PoseStamped, base + 'pose',
                                     lambda m, s=slot: self.tick('detector%d' % s), 10)
        self.create_subscription(Vector3Stamped, '/step_block/level', self.on_level, 10)
        self.slam_poses = collections.deque(maxlen=30)      # (stamp, rotation, position) of the last 3 s
        self.create_subscription(Odometry, '/rko_lio/odom', self.on_slam, 10)
        for name in ('tape', 'lower', 'upper', 'edges'):
            self.create_subscription(PointCloud2, '/step_block/' + name,
                                     lambda m, k=name: self.on_cloud(k, m), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/ouster/overview',
                                 lambda m: self.on_cloud('overview', m), qos_profile_sensor_data)
        # Other robots are not started from here: each one publishes its IMU on the shared network as
        # /<agent>/imu/data_filtered, and an agent counts as alive while that topic keeps arriving.
        self.agents = list(self.declare_parameter('agents', ['agent1', 'agent2', 'agent3']).value)
        self.agent_stale_s = float(self.declare_parameter('agent_stale_s', 1.0).value)
        self.agent_rpy = {}
        for name in self.agents:
            self.create_subscription(Imu, '/%s/imu/data_filtered' % name,
                                     lambda m, a=name: self.on_agent_imu(a, m), qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/formation/slots_lidar', self.on_slots, 1)
        self.create_subscription(Float64MultiArray, '/formation/est_lidar', self.on_ests, 1)
        # Until platform_perception publishes them, show the configured slots as they are with the
        # platform yaw at zero (lidar x = formation x, y mirrored: its frame is z-down).
        try:
            from gtbot_formation.relative_state import OFFSETS
            self.default_slots = [v for x, y in OFFSETS for v in (float(x), float(-y))]
        except Exception:       # gtbot_formation not installed: no marks until the topic arrives
            self.default_slots = []
        self.create_timer(1.0, self.on_status)

    def tick(self, key):
        self.times[key].append(time.monotonic())

    def rate(self, key):
        now = time.monotonic()
        t = [x for x in self.times[key] if now - x <= RATE_WINDOW_S]
        return round((len(t) - 1) / (t[-1] - t[0]), 1) if len(t) >= 2 and t[-1] > t[0] else 0.0

    def age(self, key):
        return round(time.monotonic() - self.times[key][-1], 2) if self.times[key] else None

    def send(self, obj, key=None):
        self.hub.broadcast(key or obj['t'], json.dumps(obj, separators=(',', ':')))

    def tracked(self, slot):
        age = self.age('pose%d' % slot)
        return age is not None and age < self.pose_stale_s

    def on_pose(self, slot, msg):
        self.tick('pose%d' % slot)
        p, c = msg.pose.pose.position, msg.pose.covariance
        roll, pitch, yaw = euler_deg(msg.pose.pose.orientation)
        self.pose_age_ms = (time.time() - stamp_s(msg.header.stamp)) * 1000.0
        self.pose_xy[slot] = (p.x, p.y, p.z)
        # Where the target is in the odometry's fixed frame, using the robot pose of the same scan.
        # The target's pose reaches the browser about 0.1 s after the robot pose of its scan: paired
        # by arrival, a turning robot would smear a still target over tens of centimetres.
        fixed = {}
        if self.slam_poses:
            stamp = stamp_s(msg.header.stamp)
            when, rot, shift, (ax, ay, az, aw) = min(self.slam_poses, key=lambda pose: abs(pose[0] - stamp))
            if abs(when - stamp) < 0.06:
                w = rot @ np.array([p.x, p.y, p.z]) + shift
                o = msg.pose.pose.orientation
                fixed = {'w': [float(w[0]), float(w[1]), float(w[2])],
                         'wq': [aw * o.x + ax * o.w + ay * o.z - az * o.y, aw * o.y - ax * o.z + ay * o.w + az * o.x,
                                aw * o.z + ax * o.y - ay * o.x + az * o.w, aw * o.w - ax * o.x - ay * o.y - az * o.z]}
        # One hub key per slot: a slow browser drops old frames of a target, never a whole target.
        self.send({'t': 'pose', 'slot': slot, 'stamp': stamp_s(msg.header.stamp), 'frame': msg.header.frame_id, **fixed,
                   'x': p.x, 'y': p.y, 'z': p.z, 'roll': roll, 'pitch': pitch, 'yaw': yaw,
                   'q': [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
                         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w],
                   'range': math.hypot(p.x, p.y),
                   'sx': math.sqrt(max(c[0], 0.0)), 'sy': math.sqrt(max(c[7], 0.0)),
                   'syaw': math.degrees(math.sqrt(max(c[35], 0.0))), 'age_ms': self.pose_age_ms},
                  key='pose%d' % slot)

    def on_twist(self, slot, msg):
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        self.send({'t': 'twist', 'slot': slot, 'vx': v.x, 'vy': v.y, 'w': math.degrees(w.z)}, key='twist%d' % slot)

    def on_agent_imu(self, name, msg):
        self.tick('agent:' + name)
        self.agent_rpy[name] = msg.orientation

    def agent_status(self, name):
        age = self.age('agent:' + name)
        alive = age is not None and age < self.agent_stale_s
        out = {'name': name, 'alive': alive, 'rate': self.rate('agent:' + name) if alive else 0.0, 'age_s': age}
        if alive and name in self.agent_rpy:
            out['roll'], out['pitch'], out['yaw'] = euler_deg(self.agent_rpy[name])
        return out

    def on_ests(self, msg):
        k, d = (-1.0 if self.lidar_to_robot_180 else 1.0), msg.data
        self.send({'t': 'ests', 'list': [[k * d[i], k * d[i + 1], d[i + 2] > 0.5] for i in range(0, len(d) - 2, 3)]})

    def on_slots(self, msg):
        self.tick('slots')
        self.send_slots(msg.data)

    def send_slots(self, d):
        # In the lidar's frame, like the overview: same 180 deg turn into the robot's frame.
        k = -1.0 if self.lidar_to_robot_180 else 1.0
        self.send({'t': 'slots', 'xy': [[k * d[i], k * d[i + 1]] for i in range(0, len(d) - 1, 2)]})

    def on_slam(self, msg):
        self.tick('slam')
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        rot = np.array([[1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
                        [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
                        [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)]])
        self.slam_poses.append((stamp_s(msg.header.stamp), rot, np.array([p.x, p.y, p.z]), (q.x, q.y, q.z, q.w)))
        roll, pitch, yaw = euler_deg(msg.pose.pose.orientation)
        self.send({'t': 'slam', 'stamp': stamp_s(msg.header.stamp), 'x': p.x, 'y': p.y, 'z': p.z,
                   'roll': roll, 'pitch': pitch, 'yaw': yaw})

    def on_level(self, msg):
        self.tick('level')
        self.send({'t': 'level', 'roll': msg.vector.x, 'pitch': msg.vector.y, 'valid': msg.vector.z > 0.5})

    def on_cloud(self, kind, msg):
        self.tick(kind)
        xyz, intensity = cloud_arrays(msg)
        # The overview comes in the Ouster's lidar frame (+x towards its cable); everything shown is in
        # the robot's frame (x forward, y left), 180 deg about z from it. The detector's own clouds
        # and poses are already published in the robot's frame.
        if kind == 'overview' and self.lidar_to_robot_180:
            xyz = xyz * np.array([-1.0, -1.0, 1.0], np.float32)
        # Keep only the points that belong to a target being tracked. Before a target is confirmed
        # step_block_node shows whatever candidate it is looking at, which may be another
        # reflective object metres away; while nothing is tracked, everything is shown.
        if kind != 'overview' and len(xyz) and self.target_cloud_gate_m > 0:
            centres = [self.pose_xy[s] for s in range(self.max_targets) if self.tracked(s) and s in self.pose_xy]
            if centres:
                # Near a target in plan view and at its height: the detector's search box has no
                # floor, so its edge points also include whatever lies below the target (the
                # surface it stands on, the ground, water), which is not part of the target.
                keep = np.zeros(len(xyz), bool)
                for cx, cy, cz in centres:      # cz = bottom of the target's base; the block is 0.19 m tall
                    keep |= ((np.hypot(xyz[:, 0] - cx, xyz[:, 1] - cy) <= self.target_cloud_gate_m) &
                             (xyz[:, 2] >= cz - 0.05) & (xyz[:, 2] <= cz + 0.30))
                xyz = xyz[keep]
                intensity = None
        self.counts[kind] = len(xyz)
        # The overview arrives at 2 Hz while the robot's pose arrives at 10 Hz: drawn relative to the
        # lidar it would be dragged along with the robot until the next cloud. With the odometry
        # running it is sent in the fixed frame instead, using the pose of the scan it came from.
        fixed = False
        if self.slam_poses and len(xyz):       # the target's own points too: they arrive later still
            stamp = stamp_s(msg.header.stamp)
            when, rot, shift, _ = min(self.slam_poses, key=lambda pose: abs(pose[0] - stamp))
            if abs(when - stamp) < 0.2:
                xyz = xyz @ rot.T + shift
                fixed = True
        self.hub.broadcast(kind, encode_cloud(kind, xyz, intensity, fixed), binary=True)

    def on_status(self):
        now = time.monotonic()
        if self.default_slots and (self.age('slots') is None or self.age('slots') > 2.0):
            self.send_slots(self.default_slots)
        if now - self.chrony_at > 5.0:
            self.chrony, self.chrony_at = chrony_status(), now
        # Only this robot's nodes: other robots run nodes of the same name under their own namespace
        # (/agent1/hwt9053_node), which must not make the IMU here look started.
        alive = set(name for name, ns in self.get_node_names_and_namespaces() if ns in ('/', '/ouster'))
        self.hub.alive_nodes = alive
        targets = []
        for slot in range(self.max_targets):
            det_age = self.age('detector%d' % slot)
            if self.tracked(slot):
                targets.append({'slot': slot, 'rate': self.rate('pose%d' % slot),
                                'detected': det_age is not None and det_age < self.pose_stale_s})
        ages = [self.age('pose%d' % t['slot']) for t in targets]
        pose_age = min(ages) if ages else None
        self.send({
            't': 'status', 'host': socket.gethostname(), 'time': time.time(),
            'rate': {'pose': max([t['rate'] for t in targets] or [0.0]),
                     **{k: self.rate(k) for k in ('level', 'overview', 'tape')}},
            'targets': targets,
            'tracking': bool(targets),
            'detected': any(t['detected'] for t in targets),
            'pose_age_s': pose_age, 'latency_ms': self.pose_age_ms,
            'nodes': {n: n in alive for n in WATCHED_NODES},
            'agents': [self.agent_status(a) for a in self.agents],
            'points': dict(self.counts), 'clock': self.chrony, 'clients': len(self.hub.clients),
        })


def model_path():
    """The STL that step_block_node fits (millimetres), drawn at the pose in the browser."""
    try:
        return os.path.join(get_package_share_directory('ouster_cluster'), 'models', 'StepBlockTarget_assem1.STL')
    except Exception:       # ouster_cluster not installed: the page falls back to plain boxes
        return ''


class Model(tornado.web.RequestHandler):
    def get(self):
        path = model_path()
        if not path or not os.path.isfile(path):
            raise tornado.web.HTTPError(404)
        self.set_header('Content-Type', 'model/stl')
        with open(path, 'rb') as f:
            self.write(f.read())


def main():
    rclpy.init()
    hub = Hub()
    node = WebNode(hub)
    hub.add_proc(Proc('driver', '라이다 드라이버', ['ros2', 'launch', 'ouster_cluster', 'lidar.launch.py'], 'os_driver'))
    # agent_imu:=false: without the target's own gyro the KF must let yaw follow the measurement
    # (the launch default, true, makes yaw trail a turning target by ~0.9 s).
    # agent_imu_topic: while agent1's IMU arrives its yaw rate drives the KF prediction instead;
    # when it does not (robot off, Wi-Fi gap) the detector carries on as before.
    hub.add_proc(Proc('detector', '스텝블록 검출',
                      ['ros2', 'launch', 'ouster_cluster', 'step_block.launch.py', 'agent_imu:=false',
                       'agent_imu_topic:=/agent1/imu/data_filtered'], 'step_block_node'))
    # HWT9053 with the Madgwick filter, no RViz: /imu/data_raw, /imu/mag and /imu/data_filtered (use this one).
    hub.add_proc(Proc('imu', 'IMU',
                      ['ros2', 'launch', 'hwt9053_driver', 'hwt9053_madgwick.launch.py', 'use_rviz:=false'], 'hwt9053_node'))
    # u-blox receiver with NTRIP corrections (needs internet for RTK): /gnss/fix, /gnss/rtk_status.
    # Its own live map is on port 8000; open_map:=false because nobody sits at the robot's screen.
    hub.add_proc(Proc('gnss', 'GNSS', ['ros2', 'launch', 'gtbot_gnss', 'gnss.launch.py', 'open_map:=false'], 'gnss_node'))
    # Lidar-inertial odometry of the robot itself (rko_lio + the external IMU with its 2 g fix).
    # Needs the lidar driver and the IMU running; keep the robot still for the first second.
    hub.add_proc(Proc('slam', '위치 추정 (SLAM)', ['/home/hero/hero_ws/src/gtbot_slam/run.sh'], 'rko_lio_online_node'))
    web_dir = os.path.join(get_package_share_directory('gtbot_web'), 'web')
    # colcon --symlink-install leaves every file here a link into the source tree, and Ubuntu 24.04's
    # tornado answers 403 for a link that leaves the served directory: serve the directory the files are in.
    web_dir = os.path.dirname(os.path.realpath(os.path.join(web_dir, 'index.html')))
    app = tornado.web.Application([
        (r'/ws', Feed, {'hub': hub}),
        (r'/model.stl', Model),
        (r'/(.*)', Static, {'path': web_dir, 'default_filename': 'index.html'}),
    ], websocket_ping_interval=1, websocket_ping_timeout=3)   # a vanished browser (Wi-Fi gone) counts as closed within ~3 s
    app.listen(node.port, address=node.address)
    node.get_logger().info('web view on http://%s:%d/ (files: %s)' % (
        socket.gethostname() if node.address == '0.0.0.0' else node.address, node.port, web_dir))

    def spin_quietly():
        try:
            rclpy.spin(node)
        except Exception:       # Ctrl+C / shutdown while waiting: nothing to report
            pass
    spin = threading.Thread(target=spin_quietly, daemon=True)
    spin.start()
    tornado.ioloop.PeriodicCallback(hub.watch_viewers, 200).start()
    # SIGTERM (systemd, `kill`) must also take the started programs down, not only Ctrl+C.
    signal.signal(signal.SIGTERM, lambda *_: hub.loop.add_callback_from_signal(hub.loop.stop))
    try:
        hub.loop.start()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # a second Ctrl+C must not cut the cleanup short
        hub.stop_all(wait=True)
        rclpy.try_shutdown() if hasattr(rclpy, 'try_shutdown') else rclpy.shutdown()
        # Let the spin thread return before the interpreter exits; exiting under it aborts the
        # process ("terminate called without an active exception", exit code -6).
        spin.join(timeout=3.0)


if __name__ == '__main__':
    main()
