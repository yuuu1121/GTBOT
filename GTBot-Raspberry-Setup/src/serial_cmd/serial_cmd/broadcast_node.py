#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
broadcast_node
터미널에 입력한 명령을 "실행 시각이 찍힌" ScheduledCmd 로 발행한다.
각 Pi 의 serial_cmd_node 는 자기 시계가 exec_time 이 되는 순간 시리얼로 쏘므로,
chrony 로 시계가 맞춰진 모든 Pi 가 네트워크 지연과 무관하게 동시에 동작한다.

명령마다 ack 를 모아 "정말 동시에 실행됐는지" 를 수치로 판정한다 (PASS / FAIL / UNSURE).
  실제 실행 시각 오차 = (Pi 가 보고한 전송 오차) - (그 Pi 시계의 기준 시계 대비 오프셋, chrony)
  편차 = max - min 이 sync_tolerance_ms 이내이고, 모든 Pi 가 응답했고, 시계가 동기화돼 있으면 PASS.
chrony 값이 없으면 PC 가 직접 잰 왕복 프로브(ClockProbe) 값으로 대략 판정한다 (UNSURE 가능).

입력 형식
  1001              -> 전체 Pi 에 lead_time 초 뒤 실행. (periodic_cmd 이면 resync 자동 시작)
  x                 -> 전체 Pi 에 lead_time 초 뒤 실행. (stop_cmd 이면 resync 자동 중지)
  @r1,r2 1001       -> robot_id 가 r1, r2 인 Pi 만 (IP 도 가능: @192.168.10.15 1001)
  blink [period]    -> blink_period(1s) 마다 blink_cmd("100") 를 전 Pi 에 동시 예약 전송 (한 번 깜빡임 반복).
                       STM32 자체 타이머 대신 Pi 시계로 매 깜빡임을 맞추므로 장치 간 주기 차이가 없다.
                       @r1,r2 blink 0.5 처럼 대상/주기 지정 가능. x 또는 blink off 로 중지
  seq [cycle] [r1:2010 r2:2020 ...]
                    -> 로봇을 순서대로 하나씩 "이 시각에 너 깜빡여" 하고 예약 전송하는 순차 모드.
                       한 바퀴(cycle, 기본 seq_cycle=1s) 를 스텝 수로 나눈 간격으로 PC 가 매 스텝 시각을 찍어 보낸다
                       (3대면 3Hz 틱, 로봇마다 1Hz). 스텝 생략 시 seq_steps 파라미터. seq off 또는 x 로 중지
  show [r1:2010 ...] -> show_phases 프로그램을 반복: 기본 "seq 1.0 6" (6초 순차, 한 바퀴 1초) ->
                       "seq 0.5 6" (6초 두 배 빠르게) -> "all 1.0 6" (6초 모두 같은 시각에, 1초 주기) -> 처음부터.
                       all 단계는 로봇마다 자기 명령을 같은 exec_time 으로 보내 로봇 간 편차로 판정. x 또는 show off 로 중지
  cam [every] [lead_ms]
                    -> 카메라 동기 모드. stellarhd_cam 의 노출 시각표(/stellarhd/exposure_sched) 로 every 프레임마다
                       (기본 cam_every=30, 30fps 면 ≈1Hz) 그 프레임의 셔터 lead_ms(기본 cam_lead_ms=15) 전에
                       cam_cmd("2010", 한 번 깜빡임) 를 예약 전송한다. 매 발광마다 발행 직전의 최신 시각표로
                       1초 뒤 셔터 시각을 다시 외삽하므로 카메라 주기 드리프트/chrony 보정이 누적되지 않는다.
                       @r1 cam 30 15 처럼 대상 지정. cam off 또는 x 로 중지. 요약 줄에 "밝음 n/m" 은 목표
                       프레임의 최대 밝기가 cam_bright 이상이었던 횟수 (마커가 실제로 찍혔는지).
  camcal [from] [to] [step] [n]
                    -> 셔터 오프셋 캘리브레이션. lead 를 from..to ms 로 step 씩 바꿔가며 각 n 회 발광하고
                       목표 프레임의 밝기를 표로 찍는다. 밝은 lead 구간의 중심에서 cam_shutter_offset_ms 를 구해
                       바로 적용하고, yaml 에 적을 값을 알려준다 (기본 -20 20 5 2, 약 5초). 한 번에 camcal_max_sec(10s)
                       를 넘는 스윕은 시작하지 않는다. x 로 중단
  * cam/camcal 발광은 cam_max_hz(4Hz) 를 넘지 않는다 (마커 회로 보호. STM32 코드상 6Hz 이상은 어차피 안 됨)
  resync on | off   -> 주기 재동기화 수동 시작/중지 (명령 전송 없음)
  probe             -> 각 Pi 시계와 PC 시계 차이를 왕복 프로브로 측정해 표로 출력
  tol <ms>          -> 판정 허용 편차 변경
  status            -> 현재 상태 (resync 횟수/다음 시각, 시계 표)
  q                 -> 종료

resync: periodic_cmd("1001") 를 보낸 뒤 resync_period(10s) 마다 resync_cmds(["x","1001"])
        를 resync_gap(1s) 간격으로 다시 보내 장치 간 깜빡임 위상 드리프트를 잡는다.
        즉 10초마다 모든 장치가 동시에 1초 꺼졌다가 동시에 다시 켜진다 (눈으로 확인 가능).
        매 resync 마다 "resync #n ... PASS/FAIL" 한 줄이 찍히므로 동작 여부를 바로 알 수 있다.
blink:  blink_report_every(10) 회마다 "blink #11~#20: PASS 10/10, 최대 편차 …" 요약 한 줄, FAIL 은 즉시 상세 출력.
seq:    각 스텝은 로봇 한 대(또는 지정 묶음)에만 가므로 "편차" 대신 예약 시각 대비 실제 실행 시각오차(|실제|) 로 판정.
        seq_report_every(30) 스텝마다 요약 한 줄.
show:   단계가 끝날 때마다 "show 1바퀴 2/3 seq 0.5s×6s: PASS 36/36, 최대 시각오차 …" 요약 한 줄.
"""

import math
import socket
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from builtin_interfaces.msg import Time as TimeMsg
from serial_cmd_msgs.msg import (ScheduledCmd, CmdAck, ClockProbe, ClockProbeReply,
                                 ExposureSchedule, FramePeak)


def float_to_stamp(t):
    sec = int(t)
    return TimeMsg(sec=sec, nanosec=int((t - sec) * 1e9))


def stamp_to_float(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


# 매 전송마다 로그를 찍지 않고 report_every 회마다 요약하는 주기 모드
QUIET_KINDS = ('blink', 'seq', 'show', 'cam', 'camcal')


def host_key(robot_id, addr):
    return f'{robot_id}@{addr}' if addr else robot_id


def ref_name(clock_ref):
    """'192.168.10.30 s4' -> '192.168.10.30'"""
    return clock_ref.split(' ')[0] if clock_ref else ''


class BroadcastNode(Node):

    def __init__(self):
        super().__init__('serial_cmd_broadcast')
        sched_topic = self.declare_parameter('sched_topic', 'serial_cmd_sched').value
        ack_topic = self.declare_parameter('ack_topic', 'serial_cmd_ack').value
        probe_topic = self.declare_parameter('probe_topic', 'serial_cmd_probe').value
        probe_reply_topic = self.declare_parameter(
            'probe_reply_topic', 'serial_cmd_probe_reply').value
        # 입력 후 실제 실행까지 여유 시간(초). 모든 Pi 에 메시지가 도착할 시간
        self.lead_time = float(self.declare_parameter('lead_time', 1.0).value)
        # 주기 깜빡임 명령 / 정지 명령
        self.periodic_cmd = self.declare_parameter('periodic_cmd', '1001').value
        self.stop_cmd = self.declare_parameter('stop_cmd', 'x').value
        # 재동기화
        self.resync_period = float(self.declare_parameter('resync_period', 10.0).value)
        self.resync_cmds = list(self.declare_parameter('resync_cmds', ['x', '1001']).value)
        self.resync_gap = float(self.declare_parameter('resync_gap', 1.0).value)
        self.resync_enabled = bool(self.declare_parameter('resync_enabled', True).value)
        # resync 판정을 매번 상세히 찍을지 (false 면 PASS 는 한 줄, 아니면 상세)
        self.resync_verbose = bool(self.declare_parameter('resync_verbose', False).value)
        # blink: Pi 시계로 매 깜빡임을 직접 쏘는 모드
        self.blink_cmd = self.declare_parameter('blink_cmd', '100').value
        self.blink_period = float(self.declare_parameter('blink_period', 1.0).value)
        self.blink_report_every = int(self.declare_parameter('blink_report_every', 10).value)
        # seq: 로봇을 순서대로 하나씩, PC 가 스텝마다 실행 시각을 찍어 보내는 순차 모드
        self.seq_steps = list(self.declare_parameter(
            'seq_steps', ['r1:2010', 'r2:2020', 'r3:2030']).value)
        self.seq_cycle = float(self.declare_parameter('seq_cycle', 1.0).value)
        self.seq_report_every = int(self.declare_parameter('seq_report_every', 30).value)
        # show: "mode cycle duration" 단계들을 순서대로 돌고 반복. mode = seq(순차) | all(모두 같은 시각)
        self.show_phases = list(self.declare_parameter(
            'show_phases', ['seq 1.0 6', 'seq 0.5 6', 'all 1.0 6']).value)
        # 판정
        self.sync_tolerance_ms = float(self.declare_parameter('sync_tolerance_ms', 5.0).value)
        self.ack_wait = float(self.declare_parameter('ack_wait', 0.5).value)
        # cam: 카메라 노출 시각표에 맞춰 한 번 깜빡임을 예약 전송
        self.cam_cmd = self.declare_parameter('cam_cmd', '2010').value
        self.cam_every = int(self.declare_parameter('cam_every', 30).value)
        self.cam_lead_ms = float(self.declare_parameter('cam_lead_ms', 15.0).value)
        self.cam_shutter_offset_ms = float(self.declare_parameter('cam_shutter_offset_ms', 0.0).value)
        self.cam_flash_ms = float(self.declare_parameter('cam_flash_ms', 33.0).value)
        self.cam_bright = int(self.declare_parameter('cam_bright', 128).value)
        self.cam_report_every = int(self.declare_parameter('cam_report_every', 10).value)
        self.cam_sched_max_age = float(self.declare_parameter('cam_sched_max_age', 1.0).value)
        # 발광 상한: 마커 회로 보호 (STM32 코드상 6Hz 이상은 어차피 안 됨). cam/camcal 모두 이 Hz 를 넘지 않게 every 를 올린다
        self.cam_max_hz = float(self.declare_parameter('cam_max_hz', 4.0).value)
        self.camcal_every = int(self.declare_parameter('camcal_every', 8).value)
        self.camcal_range = list(self.declare_parameter('camcal_range', [-20.0, 20.0, 5.0]).value)
        self.camcal_n = int(self.declare_parameter('camcal_n', 2).value)
        # 측정(camcal) 한 번의 최대 길이(초). 넘으면 시작하지 않음
        self.camcal_max_sec = float(self.declare_parameter('camcal_max_sec', 10.0).value)
        sched_topic_cam = self.declare_parameter('cam_sched_topic', '/stellarhd/exposure_sched').value
        peak_topic = self.declare_parameter('cam_peak_topic', '/stellarhd/frame_peak').value
        # 시계 프로브
        self.probe_count = int(self.declare_parameter('probe_count', 8).value)
        self.probe_interval = float(self.declare_parameter('probe_interval', 0.05).value)
        self.probe_settle = float(self.declare_parameter('probe_settle', 0.3).value)

        self.pub = self.create_publisher(ScheduledCmd, sched_topic, 10)
        self.ack_sub = self.create_subscription(CmdAck, ack_topic, self.ack_callback, 50)
        self.probe_pub = self.create_publisher(ClockProbe, probe_topic, 50)
        self.probe_sub = self.create_subscription(
            ClockProbeReply, probe_reply_topic, self.probe_callback, 50)

        # 카메라 노출 시각표 / 프레임 밝기
        self.sched = None
        self.sched_rx_t = 0.0
        self.sched_lock = threading.Lock()
        self.peaks = {}            # frame_index -> (peak, bright_count)
        self.peaks_lock = threading.Lock()
        self.sched_sub = self.create_subscription(
            ExposureSchedule, sched_topic_cam, self.sched_callback, 10)
        self.peak_sub = self.create_subscription(FramePeak, peak_topic, self.peak_callback, 30)

        self.host = socket.gethostname()
        self.seq = 0
        self.seq_lock = threading.Lock()

        # 주기 전송 상태 (resync, blink 공용)
        self.periodic = {
            kind: {'thread': None, 'stop': threading.Event(), 'targets': [], 'count': 0,
                   'next_t': None, 'last_exec_t': 0.0, 'period': 0.0, 'cmds': [],
                   'steps': [], 'report_every': 1, 'n_cmds': 1, 'phase_txt': '',
                   'stats': {'n': 0, 'pass': 0, 'max_spread': 0.0, 'first_k': 0,
                             'bright': 0, 'seen': 0}}
            for kind in ('resync', 'blink', 'seq', 'show', 'cam', 'camcal')}

        # 판정 대기 중인 명령: seq_id -> dict
        self.pending = {}
        self.pending_lock = threading.Lock()

        # 시계 프로브 결과: host_key -> dict(offset_ms, delay_ms, n, t)
        self.clock = {}
        self.probe_samples = {}   # burst_id -> {host_key: [(offset_ms, delay_ms), ...]}
        self.probe_lock = threading.Lock()
        self.probe_burst = 0
        self.probe_running = threading.Lock()

        self.tty = None
        self.get_logger().info(
            f'명령 입력 후 Enter -> {sched_topic} 발행 (lead_time={self.lead_time}s, '
            f'resync {self.resync_period}s {self.resync_cmds}, 판정 허용 편차 '
            f'{self.sync_tolerance_ms}ms, q: 종료)')

    # ---------- 발행 ----------

    def next_seq(self, prefix=''):
        with self.seq_lock:
            self.seq += 1
            return f'{prefix}{self.host}-{self.seq}'

    def wait_for_subscribers(self, timeout=2.0):
        """수신 노드가 아직 발견되지 않았으면 잠시 기다린다 (첫 명령 유실 방지)."""
        deadline = time.time() + timeout
        while self.pub.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.05)
        n = self.pub.get_subscription_count()
        if n == 0:
            self.get_logger().warn('수신 노드(serial_cmd_node)가 하나도 발견되지 않음')
        return n

    def send(self, cmds, targets, exec_t, seq_prefix='', periodic=None, probe=True):
        """한 묶음(targets 에 cmds) 예약 전송. periodic: (kind, k) 주기 전송이면 지정. probe: 발송 뒤 시계 프로브"""
        return self.send_groups([(targets, cmds)], exec_t, seq_prefix, periodic, probe)

    def send_groups(self, groups, exec_t, seq_prefix='', periodic=None, probe=True, tag=None):
        """groups: [(targets, cmds), ...] 를 모두 같은 exec_time, 같은 seq_id 로 발행한다.
        로봇마다 다른 명령을 같은 시각에 실행시키고 하나의 판정(로봇 간 편차)으로 묶기 위함.
        tag: finalize 에 그대로 전달할 부가 정보 (show 단계 요약용)"""
        n_sub = self.wait_for_subscribers()
        seq_id = self.next_seq(seq_prefix)
        msgs = []
        expected = 0
        all_targets, all_cmds, last_t = [], [], exec_t
        for targets, cmds in groups:
            msg = ScheduledCmd()
            msg.exec_time = float_to_stamp(exec_t)
            msg.cmds = list(cmds)
            msg.gap = self.resync_gap if len(cmds) > 1 else 0.0
            msg.targets = list(targets)
            msg.seq_id = seq_id
            msgs.append(msg)
            expected += len(targets) if targets else n_sub
            all_targets += list(targets)
            all_cmds += list(cmds)
            # ack 는 마지막 명령까지 다 보낸 뒤에 오므로 gap 만큼 더 기다린다
            last_t = max(last_t, exec_t + msg.gap * (len(cmds) - 1))
        # 대상이 한 대뿐이면 로봇 간 편차가 없으므로 예약 시각 대비 실행 시각오차로 판정
        metric = '시각오차' if expected == 1 else '편차'
        # 판정용 등록은 발행 전에 (ack 가 먼저 올 수 없게)
        entry = {
            'cmds': all_cmds, 'exec_t': exec_t, 'targets': all_targets,
            'expected': expected, 'acks': {}, 'periodic': periodic, 'done': False,
            'metric': metric, 'tag': tag,
        }
        entry['timer'] = threading.Timer(
            max(0.0, last_t + self.ack_wait - time.time()), self.finalize, args=(seq_id,))
        entry['timer'].daemon = True
        with self.pending_lock:
            self.pending[seq_id] = entry
        entry['timer'].start()
        for msg in msgs:
            self.pub.publish(msg)
        quiet = periodic and periodic[0] in QUIET_KINDS and not self.resync_verbose
        if not quiet:
            if len(groups) == 1:
                who = ','.join(all_targets) if all_targets else '전체'
                what = f'{all_cmds} -> {who}'
            else:
                what = ' | '.join(f'{list(c)} -> {",".join(t) or "전체"}' for t, c in groups)
            self.get_logger().info(
                f'[{seq_id}] {what} (수신 노드 {n_sub}개), {exec_t - time.time():.2f}s 후 실행')
        # 실행을 기다리는 동안 각 Pi 시계차를 새로 잰다 (판정 보조 자료)
        if probe:
            self.start_probe_burst()
        return seq_id

    # ---------- 주기 전송 (resync / blink) ----------

    def start_periodic(self, kind, first_exec_t, targets, cmds, period, prefix,
                       steps=None, report_every=1):
        """steps: [(targets, cmds), ...] 를 주면 k 번째 전송은 steps[(k-1) % n] 로 간다 (seq 모드)."""
        self.stop_periodic(kind, quiet=True)
        st = self.periodic[kind]
        st.update({'stop': threading.Event(), 'targets': list(targets), 'count': 0,
                   'next_t': None, 'period': period, 'cmds': list(cmds),
                   'steps': [(list(t), list(c)) for t, c in (steps or [])],
                   'report_every': max(1, int(report_every)), 'phase_txt': '',
                   'n_cmds': max([len(c) for _, c in (steps or [])] + [len(cmds)]),
                   'stats': {'n': 0, 'pass': 0, 'max_spread': 0.0, 'first_k': 0,
                             'bright': 0, 'seen': 0}})
        st['thread'] = threading.Thread(
            target=self.periodic_loop, args=(kind, first_exec_t, st['stop'], period, cmds, prefix),
            daemon=True)
        st['thread'].start()
        if st['steps']:
            order = ' -> '.join(f'{",".join(t) or "전체"}:{"/".join(c)}' for t, c in st['steps'])
            self.get_logger().info(
                f'{kind} 시작: {period:.4g}s 마다 한 스텝 (한 바퀴 {period * len(st["steps"]):.4g}s), '
                f'순서 {order}')
        else:
            who = ','.join(targets) if targets else '전체'
            self.get_logger().info(f'{kind} 시작: {period}s 마다 {list(cmds)} -> {who}')

    def stop_periodic(self, kind, quiet=False):
        st = self.periodic[kind]
        if st['thread'] and st['thread'].is_alive():
            st['stop'].set()
            st['thread'].join(timeout=1.0)
            if not quiet:
                self.get_logger().info(f'{kind} 중지 (총 {st["count"]}회 실행)')
        st['thread'] = None
        st['next_t'] = None

    def periodic_running(self, kind):
        st = self.periodic[kind]
        return st['thread'] is not None and st['thread'].is_alive()

    def periodic_loop(self, kind, first_exec_t, stop_evt, period, cmds, prefix):
        st = self.periodic[kind]
        k = 0
        while not stop_evt.is_set():
            k += 1
            exec_t = first_exec_t + k * period
            st['next_t'] = exec_t
            # 실행 시각 lead_time 전에 발행
            wait = exec_t - self.lead_time - time.time()
            if wait > 0 and stop_evt.wait(wait):
                return
            if stop_evt.is_set():
                return
            st['count'] = k
            st['last_exec_t'] = exec_t
            targets, step_cmds = st['targets'], cmds
            if st['steps']:
                targets, step_cmds = st['steps'][(k - 1) % len(st['steps'])]
            # blink/seq 는 매번 프로브하면 트래픽이 많으므로 요약 주기마다 한 번
            probe = kind not in QUIET_KINDS or k % st['report_every'] == 1
            self.send(step_cmds, targets, exec_t, seq_prefix=prefix,
                      periodic=(kind, k), probe=probe)

    # 기존 이름 유지 (resync)
    def start_resync(self, first_exec_t, targets):
        self.start_periodic('resync', first_exec_t, targets, self.resync_cmds,
                            self.resync_period, 'rs-')

    def stop_resync(self, quiet=False):
        self.stop_periodic('resync', quiet)

    def start_blink(self, first_exec_t, targets, period=None):
        self.start_periodic('blink', first_exec_t, targets, [self.blink_cmd],
                            period or self.blink_period, 'bk-',
                            report_every=self.blink_report_every)

    def start_seq(self, first_exec_t, steps, cycle):
        """steps: [(targets, cmds), ...]. 한 바퀴 cycle 초, 스텝 간격 = cycle / len(steps)"""
        interval = cycle / len(steps)
        all_cmds = [c for _, cs in steps for c in cs]
        self.start_periodic('seq', first_exec_t, [], all_cmds, interval, 'sq-',
                            steps=steps, report_every=self.seq_report_every)

    @staticmethod
    def parse_show_phases(items):
        """['seq 1.0 6', 'all 1.0 6'] -> [('seq', 1.0, 6.0), ('all', 1.0, 6.0)]"""
        phases = []
        for it in items:
            parts = it.split()
            if len(parts) != 3 or parts[0] not in ('seq', 'all'):
                raise ValueError(f'{it!r}: "seq|all <한바퀴초> <지속초>" 형식이어야 함 (예: "seq 1.0 6")')
            mode, cycle, dur = parts[0], float(parts[1]), float(parts[2])
            if cycle <= 0 or dur <= 0:
                raise ValueError(f'{it!r}: 주기/지속시간은 0 보다 커야 함')
            phases.append((mode, cycle, dur))
        return phases

    def start_show(self, start_t, steps, phases):
        """steps: [(targets, cmds), ...] (로봇별 명령), phases: [(mode, cycle, dur), ...] 를 반복"""
        self.stop_periodic('show', quiet=True)
        st = self.periodic['show']
        st.update({'stop': threading.Event(), 'targets': [], 'count': 0, 'next_t': None,
                   'period': 0.0, 'cmds': [c for _, cs in steps for c in cs],
                   'steps': [(list(t), list(c)) for t, c in steps], 'report_every': 1,
                   'n_cmds': max(len(c) for _, c in steps), 'phase_txt': '',
                   'stats': {'n': 0, 'pass': 0, 'max_spread': 0.0, 'first_k': 0,
                             'bright': 0, 'seen': 0}})
        st['thread'] = threading.Thread(
            target=self.show_loop, args=(st['stop'], start_t, steps, phases), daemon=True)
        st['thread'].start()
        order = ' -> '.join(f'{",".join(t) or "전체"}:{"/".join(c)}' for t, c in steps)
        desc = ' -> '.join(f'{m} {c:g}s×{d:g}s' for m, c, d in phases)
        self.get_logger().info(
            f'show 시작: [{desc}] 반복 (한 바퀴 {sum(d for _, _, d in phases):g}s), 로봇 순서 {order}')

    def show_loop(self, stop_evt, start_t, steps, phases):
        st = self.periodic['show']
        k = 0
        t = start_t
        rnd = 0
        while not stop_evt.is_set():
            rnd += 1
            for pi, (mode, cycle, dur) in enumerate(phases, 1):
                if mode == 'seq':
                    interval = cycle / len(steps)
                else:
                    interval = cycle
                n = max(1, int(round(dur / interval)))
                label = f'{rnd}바퀴 {pi}/{len(phases)} {mode} {cycle:g}s×{dur:g}s'
                st['phase_txt'] = label
                for i in range(n):
                    exec_t = t + i * interval
                    st['next_t'] = exec_t
                    wait = exec_t - self.lead_time - time.time()
                    if wait > 0 and stop_evt.wait(wait):
                        return
                    if stop_evt.is_set():
                        return
                    k += 1
                    st['count'] = k
                    st['last_exec_t'] = exec_t
                    if mode == 'seq':
                        groups = [steps[i % len(steps)]]
                    else:
                        groups = steps
                    self.send_groups(groups, exec_t, 'sh-', periodic=('show', k), probe=(i == 0),
                                     tag={'label': label, 'last': i == n - 1, 'n': n})
                t += dur

    def stop_others(self, keep):
        """keep 이외의 주기 모드를 조용히 멈춘다 (장치 자체 깜빡임/blink/seq 가 겹치지 않게)."""
        for kind in self.periodic:
            if kind != keep:
                self.stop_periodic(kind, quiet=True)

    def stop_all_periodic(self, quiet=False):
        for kind in self.periodic:
            self.stop_periodic(kind, quiet)

    def pending_periodic_end(self):
        """이미 발행돼 Pi 에서 대기 중인 주기 명령이 모두 끝나는 시각"""
        end = 0.0
        for st in self.periodic.values():
            if st['last_exec_t']:
                end = max(end, st['last_exec_t'] + self.resync_gap * (st['n_cmds'] - 1) + 0.05)
        return end

    # ---------- ack / 판정 ----------

    def ack_callback(self, ack):
        key = host_key(ack.robot_id, ack.host_addr)
        state = 'OK' if ack.ok else 'FAIL'
        extra = f' ({ack.message})' if ack.message else ''
        if ack.clock_synced:
            clk = f', 시계 {ack.clock_offset_ms:+.2f}ms ({ack.clock_ref})'
        else:
            clk = f', chrony 미동기({ack.clock_ref})' if ack.clock_ref else ', chrony 정보 없음'
        with self.pending_lock:
            entry = self.pending.get(ack.seq_id)
            if entry is not None:
                entry['acks'][key] = ack
                complete = len(entry['acks']) >= entry['expected']
            else:
                complete = False
        quiet = entry is not None and entry['periodic'] and not self.resync_verbose
        if not quiet:
            self.get_logger().info(
                f'  ack [{ack.seq_id}] {key}: {state} 전송오차 {ack.error_ms:+.2f}ms{clk}{extra}')
        if complete:
            self.finalize(ack.seq_id)

    def finalize(self, seq_id):
        """ack 를 모아 동시 실행 여부를 판정해 출력한다. 한 번만 실행됨."""
        with self.pending_lock:
            entry = self.pending.get(seq_id)
            if entry is None or entry['done']:
                return
            entry['done'] = True
            entry['timer'].cancel()
            del self.pending[seq_id]
        try:
            verdict, spread, lines = self.judge(entry)
        except Exception as e:   # 판정 실패가 ack 스레드를 죽이지 않도록
            self.get_logger().error(f'[{seq_id}] 판정 중 오류: {e!r}')
            return
        head = f'[{seq_id}] {entry["cmds"]}'
        kind, k = entry['periodic'] or (None, 0)
        if kind:
            head = f'{kind} #{k} {head}'
        if kind in ('seq', 'show'):
            head += f' -> {",".join(entry["targets"]) or "전체"}'
        if kind == 'show' and entry.get('tag'):
            head = f'{entry["tag"]["label"]} ' + head
        n_ack = len(entry['acks'])
        # 대상이 한 대뿐이면 장치 간 편차가 아니라 "예약 시각 대비 실행 오차" 가 판정값 (send_groups 에서 정함)
        metric = entry.get('metric', '편차')
        spread_txt = f'{metric} {spread:.2f}ms' if spread is not None else f'{metric} ?'
        summary = (f'=== 판정 {head}  {verdict}  {spread_txt} (허용 {self.sync_tolerance_ms:g}ms)  '
                   f'응답 {n_ack}/{entry["expected"]}')
        if kind in QUIET_KINDS and not self.resync_verbose:
            # 매 스텝 줄이 쏟아지지 않도록: PASS 는 모아서 요약, FAIL 은 즉시 상세
            pst = self.periodic[kind]
            st = pst['stats']
            if st['n'] == 0:
                st['first_k'] = k
            st['n'] += 1
            st['pass'] += verdict == 'PASS'
            st['max_spread'] = max(st['max_spread'], spread or 0.0)
            tag = entry.get('tag') or {}
            flush = (tag['last'] or st['n'] >= tag['n']) if kind == 'show' else st['n'] >= pst['report_every']
            if flush:
                extra = ''
                if kind == 'show':
                    extra = f' [{tag.get("label", "")}]'
                elif kind == 'seq' and pst['steps']:
                    n_step = len(pst['steps'])
                    extra = (f' (한 바퀴 {pst["period"] * n_step:.4g}s, 스텝 {pst["period"] * 1000:.0f}ms, '
                             f'{st["first_k"] // n_step + 1}~{k // n_step + 1}바퀴)')
                elif kind == 'cam':
                    extra = f' (셔터 {pst["period"]:g}ms 전, {pst["phase_txt"]})'
                self.get_logger().info(
                    f'=== {kind} #{st["first_k"]}~#{k}: PASS {st["pass"]}/{st["n"]}, '
                    f'최대 {metric} {st["max_spread"]:.2f}ms (허용 {self.sync_tolerance_ms:g}ms){extra}')
                st.update({'n': 0, 'pass': 0, 'max_spread': 0.0, 'first_k': 0, 'bright': 0, 'seen': 0})
            if verdict == 'PASS':
                return
            text = '\n'.join([summary] + ['    ' + l for l in lines])
        elif kind and not self.resync_verbose and verdict == 'PASS':
            text = summary
        else:
            text = '\n'.join([summary] + ['    ' + l for l in lines])
        # rclpy 로거는 같은 호출 지점에서 severity 를 바꾸면 예외를 내므로 줄을 나눠 호출
        if verdict == 'PASS':
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)

    def judge(self, entry):
        """(verdict, spread_ms, 설명 줄들). verdict: PASS | FAIL | UNSURE"""
        acks = list(entry['acks'].values())
        problems = []
        notes = []
        if len(acks) < entry['expected']:
            problems.append(f'응답 누락: {len(acks)}/{entry["expected"]} '
                            f'(구독자 수 기준. 구버전 serial_cmd_node 가 아직 떠 있으면 명령은 받고 ack 는 '
                            f'못 보냄 -> 각 Pi 에서 pkill -f serial_cmd_node 후 재실행. '
                            f'ros2 topic echo 도 구독자로 세어짐)')
        for a in acks:
            if not a.ok:
                problems.append(f'{host_key(a.robot_id, a.host_addr)} 실행 실패: {a.message}')
        # robot_id 중복 (다른 IP 인데 같은 이름) -> 어느 Pi 인지 구분 불가
        by_id = {}
        for a in acks:
            by_id.setdefault(a.robot_id, set()).add(a.host_addr)
        for rid, addrs in by_id.items():
            if len(addrs) > 1:
                notes.append(f'robot_id "{rid}" 중복 ({", ".join(sorted(addrs))}). '
                             f'receiver.launch.py robot_id:=r1 처럼 Pi 마다 다르게 주세요')

        # 시계 기준(frame) 정하기. 모든 Pi 가 같은 chrony 기준을 따르면 chrony 오프셋을 그대로 쓴다.
        # 한 Pi 가 다른 Pi 들의 기준 서버 자신이면 그 Pi 의 오프셋은 0 으로 본다.
        synced = [a for a in acks if a.clock_synced]
        refs = {ref_name(a.clock_ref) for a in synced}
        addrs = {a.host_addr for a in acks} | {a.robot_id for a in acks}
        server_keys = set()
        if len(refs) > 1:
            others = refs & addrs
            if len(others) == 1 and len(refs - others) == 1:
                srv = next(iter(others))
                server_keys = {host_key(a.robot_id, a.host_addr) for a in acks
                               if srv in (a.host_addr, a.robot_id)}
                notes.append(f'{srv} 가 chrony 서버 (다른 Pi 는 이 시계를 따름)')
            else:
                problems.append(
                    f'Pi 들이 서로 다른 기준 서버를 따름: '
                    + ', '.join(f'{host_key(a.robot_id, a.host_addr)}->{ref_name(a.clock_ref)}'
                                for a in synced)
                    + '. GTGUI 로 모두 같은 서버에 맞추세요 (왕복 프로브 값으로 대략 판정)')
        use_chrony = not any('기준 서버' in p for p in problems)

        rows = []
        corrected = []
        unsure = 0.0
        for a in acks:
            key = host_key(a.robot_id, a.host_addr)
            probe = self.clock.get(key)
            probe_txt = (f'왕복측정 {probe["offset_ms"]:+.1f}±{probe["delay_ms"]/2:.1f}ms'
                         if probe else '왕복측정 없음')
            if a.clock_synced and use_chrony:
                off = 0.0 if key in server_keys else a.clock_offset_ms
                src = f'chrony {a.clock_offset_ms:+.2f}ms ({a.clock_ref})'
                if probe and abs(probe['offset_ms'] - off) > probe['delay_ms'] / 2 + 3.0:
                    notes.append(f'{key}: chrony 오프셋과 왕복측정이 안 맞음 '
                                 f'({off:+.1f} vs {probe["offset_ms"]:+.1f}ms). chrony 확인')
            elif probe:
                off = probe['offset_ms']
                unsure = max(unsure, probe['delay_ms'] / 2)
                src = 'chrony 없음'
                if a.clock_ref:
                    src = f'chrony 미동기({a.clock_ref})'
            else:
                problems.append(f'{key} 시계차를 알 수 없음 (chrony 미동기 + 왕복측정 없음)')
                rows.append(f'{key:<28} 전송 {a.error_ms:+.2f}ms  시계 ?  ({probe_txt})')
                continue
            real = a.error_ms - off
            corrected.append(real)
            rows.append(f'{key:<28} 전송 {a.error_ms:+.2f}ms  시계 {src}, {probe_txt}'
                        f'  => 실제 {real:+.2f}ms')

        metric = entry.get('metric', '편차')
        if metric == '시각오차':
            # 대상이 한 대: 예약 시각 대비 실제 실행 오차의 최댓값으로 판정
            spread = max(abs(x) for x in corrected) if corrected else None
        else:
            spread = (max(corrected) - min(corrected)) if len(corrected) >= 2 else (
                0.0 if len(corrected) == 1 else None)
            metric = '편차'
        if spread is not None and spread > self.sync_tolerance_ms:
            problems.append(f'{metric} {spread:.2f}ms 가 허용 {self.sync_tolerance_ms:g}ms 초과')
        elif spread is not None and spread + unsure > self.sync_tolerance_ms:
            notes.append(f'왕복측정 불확실성 ±{unsure:.1f}ms 때문에 확신 불가. '
                         f'chrony 를 맞추면 정확해짐')

        if problems:
            verdict = 'FAIL'
        elif unsure > 0 and spread is not None and spread + unsure > self.sync_tolerance_ms:
            verdict = 'UNSURE'
        elif not acks:
            verdict = 'FAIL'
        else:
            verdict = 'PASS'
        lines = rows + [f'! {p}' for p in problems] + [f'* {n}' for n in notes]
        return verdict, spread, lines

    # ---------- 카메라 동기 (cam / camcal) ----------

    def sched_callback(self, msg):
        with self.sched_lock:
            self.sched = msg
            self.sched_rx_t = time.time()

    def peak_callback(self, msg):
        with self.peaks_lock:
            self.peaks[int(msg.frame_index)] = (int(msg.peak), int(msg.bright_count))
            if len(self.peaks) > 600:
                for key in sorted(self.peaks)[:300]:
                    del self.peaks[key]

    def peak_of(self, frame):
        with self.peaks_lock:
            return self.peaks.get(int(frame))

    def sched_snapshot(self):
        """(sched, 사유) 최신 시각표. 없거나 오래됐거나 valid 아니면 (None, 사유)"""
        with self.sched_lock:
            s, rx = self.sched, self.sched_rx_t
        if s is None:
            return None, '카메라 시각표 없음 (stellarhd_cam camera_node 실행 중인지, 토픽 이름 확인)'
        if time.time() - rx > self.cam_sched_max_age:
            return None, f'카메라 시각표가 {time.time() - rx:.1f}s 동안 안 옴'
        if not s.valid:
            return None, f'카메라 시각표 준비중 (표본 {s.fit_count}, 잔차 {s.residual_ms:.1f}ms)'
        return s, ''

    def predict_shutter(self, s, frame):
        """시각표 s 로 frame 번째 프레임의 셔터 시각(epoch) 을 외삽. 보정값 cam_shutter_offset_ms 포함"""
        base = stamp_to_float(s.frame_time)
        return base + (frame - s.frame_index) * s.period + self.cam_shutter_offset_ms / 1000.0

    def min_every(self, s):
        """cam_max_hz 를 넘지 않는 최소 프레임 간격"""
        return max(1, int(math.ceil(1.0 / (self.cam_max_hz * s.period) - 1e-9)))

    def limit_every(self, s, every, what):
        lo = self.min_every(s)
        if every < lo:
            self.get_logger().warn(
                f'{what}: {every}프레임마다 = {1 / (every * s.period):.1f}Hz 는 상한 {self.cam_max_hz:g}Hz 초과 '
                f'(마커 회로 보호) -> {lo}프레임마다({1 / (lo * s.period):.2f}Hz) 로 올림')
            return lo
        return every

    def first_target_frame(self, s, every, margin=0.3):
        """lead_time + margin 뒤에 오는 첫 프레임 번호를 every 의 배수로 올림"""
        ahead = int(math.ceil((self.lead_time + margin) / s.period))
        k = s.frame_index + ahead
        return int(math.ceil(k / every) * every)

    def start_cam(self, targets, every, lead_ms):
        s, why = self.sched_snapshot()
        if s is None:
            self.get_logger().warn(f'cam 시작 불가: {why}')
            return False
        every = self.limit_every(s, every, 'cam')
        self.stop_others('cam')
        self.stop_periodic('cam', quiet=True)
        st = self.periodic['cam']
        st.update({'stop': threading.Event(), 'targets': list(targets), 'count': 0, 'next_t': None,
                   'period': lead_ms, 'cmds': [self.cam_cmd], 'steps': [],
                   'report_every': max(1, self.cam_report_every), 'n_cmds': 1,
                   'phase_txt': f'{every}프레임마다',
                   'stats': {'n': 0, 'pass': 0, 'max_spread': 0.0, 'first_k': 0, 'bright': 0, 'seen': 0}})
        st['thread'] = threading.Thread(
            target=self.cam_loop, args=(st['stop'], targets, every, lead_ms), daemon=True)
        st['thread'].start()
        who = ','.join(targets) if targets else '전체'
        self.get_logger().info(
            f'cam 시작: {every}프레임마다 (카메라 {1 / s.period:.3f}fps, 주기 {s.period * 1000:.3f}ms -> '
            f'{1 / (s.period * every):.3f}Hz) 셔터 {lead_ms:g}ms 전에 {self.cam_cmd!r} -> {who}, '
            f'셔터 오프셋 {self.cam_shutter_offset_ms:+.1f}ms, 시각표 잔차 {s.residual_ms:.2f}ms')
        return True

    def cam_check_bright(self, st, pending, final=False):
        """발광한 목표 프레임이 찍혀 들어왔으면 밝기를 세고, report_every 회마다 요약 한 줄"""
        now = time.time()
        rest = []
        for k, frame, shutter_t in pending:
            if not final and now < shutter_t + 0.25:
                rest.append((k, frame, shutter_t))
                continue
            pk = self.peak_of(frame)
            br = st['bright_stats']
            if br['n'] == 0:
                br['first_k'] = k
            br['n'] += 1
            br['last_k'] = k
            if pk is not None:
                br['seen'] += 1
                br['peak_sum'] += pk[0]
                br['bright'] += pk[0] >= self.cam_bright
            if br['n'] >= st['report_every']:
                mean = br['peak_sum'] / br['seen'] if br['seen'] else 0.0
                missing = f', 프레임 못 받음 {br["n"] - br["seen"]}' if br['n'] != br['seen'] else ''
                self.get_logger().info(
                    f'=== cam 밝기 #{br["first_k"]}~#{br["last_k"]}: 밝음 {br["bright"]}/{br["seen"]} '
                    f'(목표 프레임 peak>={self.cam_bright}, 평균 peak {mean:.0f}{missing})')
                br.update({'n': 0, 'seen': 0, 'bright': 0, 'peak_sum': 0, 'first_k': 0, 'last_k': 0})
        if final and st['bright_stats']['n']:
            br = st['bright_stats']
            mean = br['peak_sum'] / br['seen'] if br['seen'] else 0.0
            self.get_logger().info(
                f'=== cam 밝기 #{br["first_k"]}~#{br["last_k"]}: 밝음 {br["bright"]}/{br["seen"]} '
                f'(목표 프레임 peak>={self.cam_bright}, 평균 peak {mean:.0f})')
            br.update({'n': 0, 'seen': 0, 'bright': 0, 'peak_sum': 0, 'first_k': 0, 'last_k': 0})
        return rest

    def cam_loop(self, stop_evt, targets, every, lead_ms):
        st = self.periodic['cam']
        st['bright_stats'] = {'n': 0, 'seen': 0, 'bright': 0, 'peak_sum': 0, 'first_k': 0, 'last_k': 0}
        s, _ = self.sched_snapshot()
        frame = self.first_target_frame(s, every)
        k = 0
        skipped = 0
        checks = []     # (k, frame, 셔터 시각) 아직 밝기 확인 안 한 발광
        while not stop_evt.is_set():
            checks = self.cam_check_bright(st, checks)
            s, why = self.sched_snapshot()
            if s is None:
                skipped += 1
                if skipped in (1, 10, 100):
                    self.get_logger().warn(f'cam: {why} -> 이번 발광 건너뜀')
                if stop_evt.wait(0.2):
                    return
                continue
            # 지나간 프레임이면 앞으로 당긴다 (시각표가 끊겼다가 돌아온 경우)
            if frame < s.frame_index + 1:
                frame = self.first_target_frame(s, every)
            exec_t = self.predict_shutter(s, frame) - lead_ms / 1000.0
            st['next_t'] = exec_t
            wait = exec_t - self.lead_time - time.time()
            if wait > 0 and stop_evt.wait(wait):
                break
            if stop_evt.is_set():
                break
            # 발행 직전에 최신 시각표로 다시 외삽 (여기까지 들어온 실측이 모두 반영됨)
            s2, _ = self.sched_snapshot()
            if s2 is not None:
                exec_t = self.predict_shutter(s2, frame) - lead_ms / 1000.0
            k += 1
            skipped = 0
            st['count'] = k
            st['last_exec_t'] = exec_t
            self.send([self.cam_cmd], targets, exec_t, seq_prefix='cm-', periodic=('cam', k),
                      probe=(k % st['report_every'] == 1))
            checks.append((k, frame, exec_t + lead_ms / 1000.0))
            frame += every
        # 중지: 이미 발광 예약된 것들의 밝기까지 확인하고 끝
        if checks:
            last = max(t for _, _, t in checks)
            time.sleep(max(0.0, last + 0.3 - time.time()))
            self.cam_check_bright(st, checks, final=True)

    def start_camcal(self, targets, leads, n):
        s, why = self.sched_snapshot()
        if s is None:
            self.get_logger().warn(f'camcal 시작 불가: {why}')
            return False
        every = self.limit_every(s, self.camcal_every, 'camcal')
        total = len(leads) * n * every * s.period
        if total > self.camcal_max_sec:
            self.get_logger().warn(
                f'camcal 시작 안 함: {len(leads)}단계 × {n}회 × {every}프레임 = 약 {total:.0f}s 로 '
                f'측정 상한 {self.camcal_max_sec:g}s 초과. 범위/step/회수를 줄이세요 '
                f'(예: camcal -20 20 5 2 = 약 {9 * 2 * every * s.period:.0f}s)')
            return False
        self.stop_others('camcal')
        self.stop_periodic('camcal', quiet=True)
        st = self.periodic['camcal']
        st.update({'stop': threading.Event(), 'targets': list(targets), 'count': 0, 'next_t': None,
                   'period': 0.0, 'cmds': [self.cam_cmd], 'steps': [], 'report_every': 1000,
                   'n_cmds': 1, 'phase_txt': '',
                   'stats': {'n': 0, 'pass': 0, 'max_spread': 0.0, 'first_k': 0, 'bright': 0, 'seen': 0}})
        st['thread'] = threading.Thread(
            target=self.camcal_loop, args=(st['stop'], targets, leads, n, every), daemon=True)
        st['thread'].start()
        self.get_logger().info(
            f'camcal 시작: lead {leads[0]:g}..{leads[-1]:g}ms {len(leads)}단계 × {n}회, '
            f'{every}프레임 간격 {1 / (every * s.period):.2f}Hz (약 {total:.0f}s), '
            f'현재 셔터 오프셋 {self.cam_shutter_offset_ms:+.1f}ms 기준')
        return True

    def camcal_loop(self, stop_evt, targets, leads, n, every):
        st = self.periodic['camcal']
        s, _ = self.sched_snapshot()
        frame = self.first_target_frame(s, every)
        results = []        # (lead, [peak...])
        k = 0
        for lead in leads:
            peaks = []
            st['phase_txt'] = f'lead {lead:g}ms'
            for i in range(n):
                s, why = self.sched_snapshot()
                if s is None:
                    self.get_logger().warn(f'camcal 중단: {why}')
                    return
                if frame < s.frame_index + 1:
                    frame = self.first_target_frame(s, every)
                exec_t = self.predict_shutter(s, frame) - lead / 1000.0
                st['next_t'] = exec_t
                wait = exec_t - self.lead_time - time.time()
                if wait > 0 and stop_evt.wait(wait):
                    return
                if stop_evt.is_set():
                    return
                s2, _ = self.sched_snapshot()
                if s2 is not None:
                    exec_t = self.predict_shutter(s2, frame) - lead / 1000.0
                k += 1
                st['count'] = k
                st['last_exec_t'] = exec_t
                self.send([self.cam_cmd], targets, exec_t, seq_prefix='cc-', periodic=('camcal', k),
                          probe=False)
                # 프레임이 찍혀 올 때까지 (노출 + 전송 + 디코드 ≈ 50ms) 기다렸다가 밝기 읽기
                if stop_evt.wait(max(0.0, exec_t + lead / 1000.0 + 0.15 - time.time())):
                    return
                pk = self.peak_of(frame)
                peaks.append(pk[0] if pk else -1)
                frame += every
            results.append((lead, peaks))
            vals = [p for p in peaks if p >= 0]
            mean = sum(vals) / len(vals) if vals else -1
            mark = '#' if mean >= self.cam_bright else '.'
            self.get_logger().info(f'  camcal lead {lead:+6.1f}ms  peak {peaks}  평균 {mean:6.1f}  {mark}')
        self.report_camcal(results)

    def report_camcal(self, results):
        """밝은 lead 구간(연속) 의 중심으로 셔터 오프셋을 구해 적용한다"""
        means = []
        for lead, peaks in results:
            vals = [p for p in peaks if p >= 0]
            means.append((lead, sum(vals) / len(vals) if vals else -1.0))
        bright = [i for i, (_, m) in enumerate(means) if m >= self.cam_bright]
        if not bright:
            self.get_logger().warn(
                f'camcal: 밝은 프레임이 하나도 없음 (최대 평균 {max(m for _, m in means):.0f} < {self.cam_bright}). '
                f'마커가 화면에 있는지, 범위를 넓혀야 하는지(camcal -80 80 5), cam_bright 를 낮출지 확인')
            return
        # 가장 밝은 값을 포함하는 연속 구간
        best = max(bright, key=lambda i: means[i][1])
        lo = hi = best
        while lo - 1 in bright:
            lo -= 1
        while hi + 1 in bright:
            hi += 1
        step = (means[1][0] - means[0][0]) if len(means) > 1 else 0.0
        lead_lo, lead_hi = means[lo][0], means[hi][0]
        center = (lead_lo + lead_hi) / 2.0
        width = lead_hi - lead_lo + step
        # 밝음 조건: lead ∈ [offset_used - e, offset_used - e + flash]  (e = 진짜 셔터 오프셋)
        # 중심 c = offset_used - e + flash/2  ->  e = offset_used - c + flash/2
        new_offset = self.cam_shutter_offset_ms - center + self.cam_flash_ms / 2.0
        edge = lo == 0 or hi == len(means) - 1
        self.get_logger().info(
            f'=== camcal 결과: 밝은 lead 구간 {lead_lo:+.1f} ~ {lead_hi:+.1f}ms (폭 {width:.0f}ms, '
            f'발광 {self.cam_flash_ms:g}ms 기대), 중심 {center:+.1f}ms\n'
            f'    셔터 오프셋 {self.cam_shutter_offset_ms:+.1f} -> {new_offset:+.1f}ms 로 적용. '
            f'이제 cam 의 lead 는 "실제 셔터 N ms 전" 이고 cam {self.cam_every} {self.cam_flash_ms / 2:g} 가 발광 중앙.\n'
            f'    유지하려면 serial_cmd_params.yaml 에  cam_shutter_offset_ms: {new_offset:.1f}')
        if edge:
            self.get_logger().warn('camcal: 밝은 구간이 스윕 범위 끝에 걸림. 범위를 넓혀 다시 (예: camcal -80 80 5)')
        if width < self.cam_flash_ms * 0.6:
            self.get_logger().warn(
                f'camcal: 밝은 구간 폭 {width:.0f}ms 가 발광 {self.cam_flash_ms:g}ms 보다 많이 좁음. '
                f'LED 가 서서히 밝아지거나 cam_bright 가 높은 것. 구간 중심(지금 적용한 값) 을 쓰면 됨')
        self.cam_shutter_offset_ms = new_offset

    def handle_cam(self, arg, targets):
        """cam [every] [lead_ms] | cam off"""
        if arg == 'off':
            self.stop_periodic('cam')
            return False
        tokens = arg.split()
        try:
            every = int(tokens[0]) if len(tokens) > 0 else self.cam_every
            lead = float(tokens[1]) if len(tokens) > 1 else self.cam_lead_ms
        except ValueError:
            self.get_logger().warn('사용법: cam [every프레임] [lead_ms] | cam off  (예: cam 30 15, @r1 cam 10)')
            return False
        if every < 1:
            self.get_logger().warn('every 는 1 이상')
            return False
        self.start_cam(targets, every, lead)
        return False

    def handle_camcal(self, arg, targets):
        """camcal [from] [to] [step] [n]"""
        tokens = arg.split()
        try:
            lo = float(tokens[0]) if len(tokens) > 0 else self.camcal_range[0]
            hi = float(tokens[1]) if len(tokens) > 1 else self.camcal_range[1]
            step = float(tokens[2]) if len(tokens) > 2 else self.camcal_range[2]
            n = int(tokens[3]) if len(tokens) > 3 else self.camcal_n
        except ValueError:
            self.get_logger().warn('사용법: camcal [from_ms] [to_ms] [step_ms] [회수]  (예: camcal -45 40 5 3)')
            return False
        if step <= 0 or hi < lo or n < 1:
            self.get_logger().warn('camcal: step > 0, from <= to, 회수 >= 1 이어야 함')
            return False
        leads = [lo + i * step for i in range(int(round((hi - lo) / step)) + 1)]
        self.start_camcal(targets, leads, n)
        return False

    # ---------- 시계 프로브 ----------

    def start_probe_burst(self, report=False):
        """백그라운드로 프로브 1회(여러 발) 실행. 이미 실행 중이면 건너뜀."""
        if not self.probe_running.acquire(blocking=False):
            return False
        t = threading.Thread(target=self._probe_burst, args=(report,), daemon=True)
        t.start()
        return True

    def probe_burst_blocking(self, report=True):
        if not self.probe_running.acquire(blocking=True, timeout=3.0):
            return
        self._probe_burst(report)

    def _probe_burst(self, report):
        try:
            self.probe_burst += 1
            burst = f'pb{self.probe_burst}'
            with self.probe_lock:
                self.probe_samples[burst] = {}
            for i in range(self.probe_count):
                msg = ClockProbe()
                msg.seq_id = f'{burst}-{i}'
                msg.t1 = float_to_stamp(time.time())
                self.probe_pub.publish(msg)
                time.sleep(self.probe_interval)
            time.sleep(self.probe_settle)
            with self.probe_lock:
                samples = self.probe_samples.pop(burst, {})
            now = time.time()
            for key, lst in samples.items():
                best = min(lst, key=lambda s: s[1])    # 왕복 지연이 가장 짧은 표본이 가장 정확
                self.clock[key] = {'offset_ms': best[0], 'delay_ms': best[1],
                                   'n': len(lst), 't': now}
            if report:
                self.get_logger().info(self.clock_table(samples.keys() or self.clock.keys()))
        finally:
            self.probe_running.release()

    def probe_callback(self, r):
        t4 = time.time()
        t1, t2, t3 = stamp_to_float(r.t1), stamp_to_float(r.t2), stamp_to_float(r.t3)
        offset_ms = ((t2 - t1) + (t3 - t4)) / 2 * 1000.0   # Pi 시계 - PC 시계
        delay_ms = ((t4 - t1) - (t3 - t2)) * 1000.0
        burst = r.seq_id.rsplit('-', 1)[0]
        key = host_key(r.robot_id, r.host_addr)
        with self.probe_lock:
            samples = self.probe_samples.get(burst)
            if samples is not None:
                samples.setdefault(key, []).append((offset_ms, delay_ms))

    def clock_table(self, keys=None):
        keys = list(keys or self.clock.keys())
        if not keys:
            return '시계 프로브 응답 없음 (수신 노드가 없거나 구버전)'
        lines = ['Pi 시계 - PC 시계 (왕복 프로브, ±는 왕복지연/2 = 최대 오차):']
        for key in sorted(keys):
            c = self.clock.get(key)
            if not c:
                lines.append(f'  {key:<28} 응답 없음')
                continue
            lines.append(f'  {key:<28} {c["offset_ms"]:+7.2f}ms ±{c["delay_ms"]/2:.1f}ms '
                         f'(표본 {c["n"]}, {time.time() - c["t"]:.0f}s 전)')
        return '\n'.join(lines)

    # ---------- 입력 처리 ----------

    @staticmethod
    def parse_seq_steps(tokens):
        """['r1:2010', 'r2,r3:2020', 'all:100'] -> [(['r1'], ['2010']), (['r2','r3'], ['2020']), ([], ['100'])]
        cmd 에 '/' 를 쓰면 한 스텝에 여러 명령 (예: r1:x/1001, resync_gap 간격)."""
        steps = []
        for tok in tokens:
            who, sep, cmd = tok.partition(':')
            if not sep or not cmd:
                raise ValueError(f'{tok!r}: robot_id:명령 형식이어야 함 (예: r1:2010)')
            if not cmd.isascii():
                raise ValueError(f'{tok!r}: ASCII 가 아닌 문자는 시리얼로 보낼 수 없음')
            targets = [] if who in ('', '*', 'all') else [t for t in who.split(',') if t]
            steps.append((targets, [c for c in cmd.split('/') if c]))
        return steps

    def handle_seq(self, arg, prefix_targets):
        """seq [cycle] [r1:2010 r2:2020 ...] | seq off"""
        if arg == 'off':
            self.stop_periodic('seq')
            return False
        if prefix_targets:
            self.get_logger().warn('seq 는 @대상 접두어를 쓰지 않음. 스텝에 r1:2010 처럼 직접 적으세요')
        tokens = arg.split()
        cycle = self.seq_cycle
        if tokens:
            try:
                cycle = float(tokens[0])
                tokens = tokens[1:]
            except ValueError:
                pass
        try:
            steps = self.parse_seq_steps(tokens or self.seq_steps)
        except ValueError as e:
            self.get_logger().warn(
                f'{e}\n사용법: seq [한바퀴초] [r1:2010 r2:2020 r3:2030] | seq off  '
                f'(스텝 생략 시 seq_steps 파라미터 {self.seq_steps})')
            return False
        if not steps:
            self.get_logger().warn('스텝이 없음. seq_steps 파라미터를 채우거나 seq r1:2010 r2:2020 처럼 입력')
            return False
        interval = cycle / len(steps)
        if interval < 0.05:
            self.get_logger().warn(f'스텝 간격 {interval*1000:.0f}ms 가 너무 짧음 (0.05s 이상)')
            return False
        self.stop_others('seq')
        # 첫 스텝은 lead_time 뒤, 이후 interval 마다 (periodic_loop 가 k=1 부터 더하므로 interval 을 뺀다)
        self.start_seq(time.time() + self.lead_time - interval, steps, cycle)
        return False

    def handle_show(self, arg):
        """show [r1:2010 r2:2020 ...] | show off. 단계 구성은 show_phases 파라미터"""
        if arg == 'off':
            self.stop_periodic('show')
            return False
        try:
            steps = self.parse_seq_steps(arg.split() or self.seq_steps)
            phases = self.parse_show_phases(self.show_phases)
        except ValueError as e:
            self.get_logger().warn(f'{e}\n사용법: show [r1:2010 r2:2020 r3:2030] | show off  '
                                   f'(단계: show_phases 파라미터 {self.show_phases})')
            return False
        if not steps or not phases:
            self.get_logger().warn('스텝 또는 단계가 비어 있음 (seq_steps / show_phases 파라미터)')
            return False
        for mode, cycle, _ in phases:
            interval = cycle / len(steps) if mode == 'seq' else cycle
            if interval < 0.05:
                self.get_logger().warn(f'{mode} {cycle:g}s: 스텝 간격 {interval*1000:.0f}ms 가 너무 짧음 (0.05s 이상)')
                return False
        self.stop_others('show')
        self.start_show(time.time() + self.lead_time, steps, phases)
        return False

    def handle_line(self, line):
        """True 를 돌려주면 종료."""
        if line == 'q':
            return True
        if line == 'status':
            parts = []
            for kind, st in self.periodic.items():
                if self.periodic_running(kind):
                    if kind == 'show':
                        what = f'{st["phase_txt"]}, 순서 ' + ' -> '.join(
                            f'{",".join(t) or "전체"}:{"/".join(c)}' for t, c in st['steps'])
                    elif st['steps']:
                        what = (f'한 바퀴 {st["period"] * len(st["steps"]):.4g}s, 스텝 {st["period"]:.4g}s, '
                                + ' -> '.join(f'{",".join(t) or "전체"}:{"/".join(c)}'
                                              for t, c in st['steps']))
                    elif kind == 'cam':
                        what = (f'{st["phase_txt"]}, 셔터 {st["period"]:g}ms 전, cmds {st["cmds"]}, '
                                f'targets {st["targets"] or "전체"}, 셔터 오프셋 {self.cam_shutter_offset_ms:+.1f}ms')
                    elif kind == 'camcal':
                        what = f'{st["phase_txt"]}, targets {st["targets"] or "전체"}'
                    else:
                        what = f'period {st["period"]}s, cmds {st["cmds"]}, targets {st["targets"] or "전체"}'
                    parts.append(f'{kind}=ON ({what}, 지금까지 {st["count"]}회, '
                                 f'다음 {st["next_t"] - time.time():.1f}s 후)')
                else:
                    parts.append(f'{kind}=OFF')
            self.get_logger().info(
                f'lead_time={self.lead_time}s, 허용 편차 {self.sync_tolerance_ms:g}ms, '
                f'수신 노드 {self.pub.get_subscription_count()}개, '
                + ', '.join(parts) + '\n' + self.clock_table())
            return False
        if line == 'probe':
            self.probe_burst_blocking(report=True)
            return False
        if line.startswith('tol'):
            try:
                self.sync_tolerance_ms = float(line[3:].strip())
                self.get_logger().info(f'판정 허용 편차 = {self.sync_tolerance_ms:g}ms')
            except ValueError:
                self.get_logger().warn('사용법: tol <ms>')
            return False
        if line.startswith('resync'):
            arg = line[len('resync'):].strip()
            if arg == 'off':
                self.stop_resync()
            elif arg == 'on':
                self.start_resync(time.time() + self.lead_time, self.periodic['resync']['targets'])
            else:
                self.get_logger().warn('사용법: resync on | resync off')
            return False

        targets = []
        if line.startswith('@'):
            head, _, rest = line.partition(' ')
            targets = [t for t in head[1:].split(',') if t]
            line = rest.strip()
            if not line:
                self.get_logger().warn('사용법: @r1,r2 <명령>')
                return False

        if line.startswith('blink'):
            arg = line[len('blink'):].strip()
            if arg == 'off':
                self.stop_periodic('blink')
                return False
            try:
                period = float(arg) if arg else self.blink_period
            except ValueError:
                self.get_logger().warn('사용법: blink [주기초] | blink off  (예: blink 0.5)')
                return False
            if period < 0.05:
                self.get_logger().warn('주기가 너무 짧음 (0.05s 이상)')
                return False
            # 장치 자체 깜빡임(1001)/seq 와 겹치지 않게 다른 주기 모드는 멈춤
            self.stop_others('blink')
            # 첫 깜빡임은 lead_time 뒤, 이후 period 마다 (periodic_loop 가 k=1 부터 더하므로 period 를 뺀다)
            self.start_blink(time.time() + self.lead_time - period, targets, period)
            return False

        if line == 'seq' or line.startswith('seq '):
            return self.handle_seq(line[len('seq'):].strip(), targets)
        if line == 'camcal' or line.startswith('camcal '):
            return self.handle_camcal(line[len('camcal'):].strip(), targets)
        if line == 'cam' or line.startswith('cam '):
            return self.handle_cam(line[len('cam'):].strip(), targets)
        if line == 'show' or line.startswith('show '):
            return self.handle_show(line[len('show'):].strip())

        if not line.isascii():
            self.get_logger().warn(f'{line!r}: ASCII 가 아닌 문자는 시리얼로 보낼 수 없음 (한글 입력 상태?)')
            return False

        exec_t = time.time() + self.lead_time
        if line == self.stop_cmd:
            # 먼저 주기 전송을 멈추고, 이미 발행돼 Pi 에서 대기 중인 것이 있으면
            # 그것이 끝난 뒤에 정지가 실행되도록 시각을 뒤로 민다 (x 뒤에 1001 이 와서 다시 켜지는 것 방지)
            self.stop_all_periodic()
            after = self.pending_periodic_end()
            if after > exec_t:
                self.get_logger().info(f'대기 중인 주기 명령 뒤로 정지 시각 조정 (+{after - exec_t:.2f}s)')
                exec_t = after
        self.send([line], targets, exec_t)

        if line == self.periodic_cmd and self.resync_enabled:
            self.start_resync(exec_t, targets)
        return False


def main(args=None):
    rclpy.init(args=args)
    node = BroadcastNode()
    node.tty = open('/dev/tty', 'r')
    # ack 수신을 위해 별도 스레드에서 spin, 메인 스레드는 터미널 입력
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        while rclpy.ok():
            line = node.tty.readline()
            if not line:
                break
            line = line.strip()
            if line and node.handle_line(line):
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all_periodic(quiet=True)
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
