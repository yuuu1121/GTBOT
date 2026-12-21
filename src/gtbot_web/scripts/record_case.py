#!/usr/bin/env python3
"""Record one detection regression case: every topic for some seconds, plus what a replay needs.

    record_case.py [-s SECONDS] [scene words ...]

writes <workspace>/regression_cases/<date>_<scene>/ holding bag/, step_block_node.params.yaml,
replay_args.txt and README.md (what each is for: regression_cases/README.md). The scene words name
the folder; without them the time of day does. Started by the record button of the web page
(web_server.py) or by hand.
"""
import argparse
import ctypes
import datetime
import os
import re
import shutil
import signal
import subprocess
import sys

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

MAX_S = 120.0       # raw scans are about 120 MB/s: two minutes is 14 GB
DISCOVERY_S = 1.0   # the recorder needs this long to start and find the topics (measured 1.1 s)
CASES = os.path.join(os.environ.get('GTBOT_WS_ROOT', os.path.expanduser('~/hero_ws')), 'regression_cases')
NODE = '/step_block_node'


def say(text):
    print('[case] ' + text, flush=True)     # the page shows the last line that starts like this


def record(bag, seconds, env):
    """Returns whether it was cut short: Ctrl+C, or the web server stopping."""
    # The recorder's own lines (one per topic) go to a file: on the page they push the [case] lines out of view.
    # PR_SET_PDEATHSIG: the recorder must not keep filling the disk if this script is killed outright.
    with open(bag + '.log', 'w') as log:
        rec = subprocess.Popen(['ros2', 'bag', 'record', '-a', '-o', bag, '--max-cache-size', '1000000000'],
                               stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, env=env,
                               preexec_fn=lambda: ctypes.CDLL('libc.so.6').prctl(1, signal.SIGINT))
    stopped = False
    try:
        rec.wait(timeout=seconds + DISCOVERY_S)
    except subprocess.TimeoutExpired:
        pass
    except KeyboardInterrupt:
        stopped = True
    rec.send_signal(signal.SIGINT)      # like Ctrl+C: the recorder closes the bag and writes its metadata
    try:
        rec.wait(timeout=20)
    except subprocess.TimeoutExpired:
        rec.kill()
        rec.wait()
    return stopped


def replay_args(params):
    """The node's parameters as step_block_bag_eval arguments. The tool knows fewer of them than the
    node and refuses an unknown one before it opens the bag: that is how they are told apart."""
    tool = os.path.join(get_package_prefix('ouster_cluster'), 'lib', 'ouster_cluster', 'step_block_bag_eval')
    args = ['--model-stl', params['model_stl']]
    for key, value in sorted(params.items()):
        pair = '%s=%s' % (key, str(value).lower() if isinstance(value, bool) else value)
        probe = subprocess.run([tool, '', '--param', pair], capture_output=True, text=True, timeout=10)
        if 'unknown parameter' not in probe.stderr:
            args += ['--param', pair]
    return ' '.join(args)


def main():
    parser = argparse.ArgumentParser(description='Record one detection regression case.')
    parser.add_argument('-s', '--seconds', type=float, default=10.0, help='how long to record, 1 to %.0f (default 10)' % MAX_S)
    parser.add_argument('scene', nargs='*', help='words describing the scene: they name the folder')
    args = parser.parse_args()
    # Also turns nan into 1 s: no comparison with it holds.
    seconds = args.seconds if 1.0 <= args.seconds <= MAX_S else (MAX_S if args.seconds > MAX_S else 1.0)
    now = datetime.datetime.now()
    words = ' '.join(' '.join(args.scene).split())      # one line: it goes into the README as typed
    # The words become part of a folder name: letters, digits, Hangul and . _ - only.
    scene = re.sub(r'[^0-9A-Za-z가-힣._-]+', '-', words).strip('-.')[:80] or now.strftime('%H%M%S')
    name = now.strftime('%Y-%m-%d_') + scene
    case = os.path.join(CASES, name)
    need_gb = seconds * 0.15 + 5        # 120 MB/s of scans, and room left for whatever else logs to this disk
    if shutil.disk_usage(os.path.dirname(CASES)).free < need_gb * 1e9:
        say('디스크 여유가 %.0f GB보다 적어 녹화하지 않습니다' % need_gb)
        return 1
    try:
        os.makedirs(case)       # an existing case is never written into
    except FileExistsError:
        say('같은 이름의 케이스가 이미 있습니다: ' + name)
        return 1
    env = dict(os.environ)
    # The nodes talk through gtbot_web's shared-memory profile; a recorder without it misses topics and loses scans.
    env.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE',
                   os.path.join(get_package_share_directory('gtbot_web'), 'config', 'fastdds_shm.xml'))
    say('%.0f초 녹화 중: %s' % (seconds, name))
    stopped = record(os.path.join(case, 'bag'), seconds, env)
    try:
        with open(os.path.join(case, 'bag', 'metadata.yaml')) as f:
            info = yaml.safe_load(f)['rosbag2_bagfile_information']
    except OSError:
        say('녹화 실패: bag이 닫히지 않았습니다 (%s)' % name)
        return 1
    count = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
    scans, poses = count.get('/ouster/points', 0), count.get('/step_block/pose_kf', 0)
    recorded_s = info['duration']['nanoseconds'] * 1e-9

    params, why = None, '도중에 멈춰'
    if not stopped:     # a stopped script is killed 8 s later (web_server.py STOP_INT_S); what follows takes 10
        try:
            dump = subprocess.run(['ros2', 'param', 'dump', NODE, '--no-daemon', '--spin-time', '5'],
                                  env=env, capture_output=True, text=True, timeout=30).stdout
            loaded = yaml.safe_load(dump)[NODE]['ros__parameters']
            line = replay_args(loaded)
            params = loaded
        except KeyboardInterrupt:
            stopped = True
        except (yaml.YAMLError, TypeError, KeyError, OSError, subprocess.SubprocessError):
            # detector not running, or the replay tool not built: the bag alone is still worth keeping
            why = '검출 노드가 꺼져 있거나 재생 도구가 없어'
    if params:
        with open(os.path.join(case, 'step_block_node.params.yaml'), 'w') as f:
            f.write(dump)
        with open(os.path.join(case, 'replay_args.txt'), 'w') as f:
            f.write(line + '\n')
    code = subprocess.run(['git', '-C', os.path.dirname(CASES), 'describe', '--always', '--dirty'],
                          capture_output=True, text=True).stdout.strip()
    with open(os.path.join(case, 'README.md'), 'w') as f:
        f.write('# %s\n\n## 장면\n\n%s\n\n' % (name, words or '(이름 없이 녹화)'))
        f.write('녹화 %s, %.1f초, `/ouster/points` %d장. 코드 `%s`.\n\n' % (
            now.strftime('%Y-%m-%d %H:%M:%S'), recorded_s, scans, code))
        f.write('## 저장 당시 결과\n\n`/step_block/pose_kf` %d건 (스캔 %d장 중).%s\n' % (
            poses, scans, '' if params else ' %s 파라미터는 저장하지 못했다.' % why))
    say('%s: %s — 탐지 %d건 / 스캔 %d장, %.1f초' % (
        '중단하고 저장' if stopped else '저장 완료', name, poses, scans, recorded_s))
    return 0


if __name__ == '__main__':
    sys.exit(main())
