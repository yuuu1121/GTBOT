#!/usr/bin/env python3
"""Watch the step block detector's log and write down what happened around every track event.

Tails the newest ~/.ros/log/step_block_node_*.log (follows a restarted detector) and appends to
the output file, for each "lost" / "acquired" / "facing changed" line, the gate verdicts of the
frames just before it and how far the track jumped. Needs debug_gate_log on; turns it on itself.

A recorder in snapshot mode (see a0_record.sh) holds the last ~30 s of point clouds in memory;
3 s after a "lost" or a jump this script has it written to disk, at most MAX_SNAPSHOTS times and
not more often than every 45 s. `touch <events.log>.snap` forces one (the "now" button).

  a0_watch.py <events.log>
"""
import collections
import glob
import os
import re
import subprocess
import sys
import time

OUT = sys.argv[1]
GATE = re.compile(r'gate=(.*?) candidate=')
EVENT = re.compile(r'agent (\d) (lost|acquired at x=(-?[\d.]+) y=(-?[\d.]+)|facing changed.*)')
STAMP = re.compile(r'\[(\d+\.\d+)\]')
MAX_SNAPSHOTS = 2          # ~3.6 GB each; disk is small
snapshots, last_snapshot, snapshot_due = 0, 0.0, None


def snapshot(reason):
    global snapshots, last_snapshot
    if snapshots >= MAX_SNAPSHOTS and reason != 'manual':
        return
    try:
        done = subprocess.run(['ros2', 'service', 'call', '/rosbag2_recorder/snapshot',
                               'rosbag2_interfaces/srv/Snapshot'], capture_output=True, text=True, timeout=30)
        ok = 'success=True' in done.stdout
    except Exception as error:
        ok, done = False, error
    snapshots += ok
    last_snapshot = time.time()
    write('%s POINT CLOUD SNAPSHOT %s (%s, #%d): the 30 s before this time' % (
        time.strftime('%H:%M:%S'), 'saved' if ok else 'FAILED - recorder not running?', reason, snapshots))


def snapshot_tick():
    global snapshot_due
    flag = OUT + '.snap'
    if os.path.exists(flag):
        os.remove(flag)
        snapshot('manual')
    if snapshot_due and time.time() >= snapshot_due:
        snapshot_due = None
        snapshot('automatic')


def newest():
    files = glob.glob(os.path.expanduser('~/.ros/log/step_block_node_*.log'))
    return max(files, key=os.path.getmtime) if files else None


def gate_log_on():
    subprocess.run(['ros2', 'param', 'set', '/step_block_node', 'debug_gate_log', 'true'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20)


def write(text):
    with open(OUT, 'a') as f:
        f.write(text + '\n')


def main():
    path, handle = None, None
    recent = collections.deque(maxlen=40)      # (stamp, verdict, detail) of the last 4 s
    last_pos = {}                              # slot -> (x, y) where it was last acquired
    idle = 0.0
    while True:
        now = newest()
        if now != path and now:
            path, handle = now, open(now)
            handle.seek(0, os.SEEK_END)
            recent.clear()
            write('%s watching %s' % (time.strftime('%H:%M:%S'), os.path.basename(now)))
            try:
                gate_log_on()
            except Exception as error:         # detector not up yet: retried below
                write('  could not enable debug_gate_log: %s' % error)
        line = handle.readline() if handle else ''
        snapshot_tick()
        if not line:
            time.sleep(0.2)
            idle += 0.2
            if idle > 30 and handle:           # no frames logged: gate log off (detector restarted)
                idle = 0.0
                try:
                    gate_log_on()
                except Exception:
                    pass
            continue
        idle = 0.0
        stamp = STAMP.search(line)
        stamp = float(stamp.group(1)) if stamp else time.time()
        gate = GATE.search(line)
        if gate or 'no target' in line:
            detail = line[line.find('| candidate=') + 2:].strip()[:330] if '| candidate=' in line else ''
            recent.append((stamp, gate.group(1) if gate else 'no target', detail))
            continue
        event = EVENT.search(line)
        if not event:
            continue
        slot, what = event.group(1), event.group(2)
        clock = time.strftime('%H:%M:%S', time.localtime(stamp))
        text = '%s a%s %s' % (clock, slot, what)
        if event.group(3):
            position = (float(event.group(3)), float(event.group(4)))
            if slot in last_pos:
                jump = ((position[0] - last_pos[slot][0]) ** 2 + (position[1] - last_pos[slot][1]) ** 2) ** 0.5
                text += '  (%.2f m from where it was acquired before%s)' % (jump, ' <-- JUMP' if jump > 0.3 else '')
            last_pos[slot] = position
        global snapshot_due
        if (what == 'lost' or 'JUMP' in text) and not snapshot_due and time.time() - last_snapshot > 45:
            snapshot_due = time.time() + 3.0
        window = [r for r in recent if stamp - r[0] < 3.0]
        counts = collections.Counter(r[1] for r in window)
        text += '\n    last 3 s: ' + ', '.join('%s x%d' % kv for kv in counts.most_common())
        rejected = [r for r in window if r[1] != 'accepted' and r[2]]
        if rejected:
            text += '\n    last rejected frame: ' + rejected[-1][2]
        write(text)


if __name__ == '__main__':
    main()
