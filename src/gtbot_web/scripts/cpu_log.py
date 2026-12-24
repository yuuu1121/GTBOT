#!/usr/bin/env python3
"""CPU use of the whole computer, written to a file every few seconds whether or not the web is running.

One file per day in ~/gtbot_cpu_logs (cpu_YYYY-MM-DD.csv), the newest KEEP_DAYS kept. Each line is forced
to disk, so a freeze or a power cut loses at most the last few seconds.

cpu_pct, free_pct and c0..: percent of the cores (c3 = core 3). p1..: the processes that used the most,
in percent of ONE core (100 = one core fully used), and the core each last ran on.
"""
import csv
import glob
import os
import time

LOG_DIR = os.path.expanduser('~/gtbot_cpu_logs')
PERIOD_S = 5.0
KEEP_DAYS = 14
TOP_N = 5
TICK = os.sysconf('SC_CLK_TCK')
PLAIN = ('python', 'python3', 'bash', 'sh')   # names that say nothing: the script they run is shown instead


def cores():
    """{'cpu': (busy, total), 'cpu0': ...} in clock ticks since boot; 'cpu' is all cores together."""
    out = {}
    with open('/proc/stat') as f:
        for line in f:
            if not line.startswith('cpu'):
                break
            v = line.split()
            t = [int(x) for x in v[1:9]]
            out[v[0]] = (sum(t) - t[3] - t[4], sum(t))   # idle and waiting for the disk are not busy
    return out


def pct(a, b, k):
    if k not in a or k not in b or b[k][1] == a[k][1]:   # a core that is switched off
        return ''
    return round(100.0 * (b[k][0] - a[k][0]) / (b[k][1] - a[k][1]), 1)


def procs():
    """{pid: (name, CPU seconds used so far, core it last ran on)}"""
    out = {}
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            with open('/proc/%s/stat' % d) as f:
                s = f.read()
        except OSError:   # it ended between the listing and the read
            continue
        v = s[s.rindex(')') + 2:].split()   # the name may hold spaces and brackets: count from its end
        out[int(d)] = (s[s.index('(') + 1:s.rindex(')')], (int(v[11]) + int(v[12])) / TICK, int(v[36]))
    return out


def label(pid, name):
    if name not in PLAIN:
        return name
    try:
        with open('/proc/%d/cmdline' % pid, 'rb') as f:
            args = f.read().split(b'\0')[1:]
    except OSError:
        return name
    for a in args:
        if a and not a.startswith(b'-'):
            return os.path.basename(a.decode(errors='replace'))[:30]
    return name


def main():
    os.makedirs(LOG_DIR, exist_ok=True)
    n = os.cpu_count()
    head = ['time', 'cpu_pct', 'free_pct', 'load1'] + ['c%d' % i for i in range(n)]
    for i in range(1, TOP_N + 1):
        head += ['p%d' % i, 'p%d_cpu' % i, 'p%d_core' % i]
    day = f = w = None
    c0, p0, t0 = cores(), procs(), time.monotonic()
    while True:
        time.sleep(PERIOD_S)
        c1, p1, t1 = cores(), procs(), time.monotonic()
        today = time.strftime('%Y-%m-%d')
        if today != day:
            if f:
                f.close()
            path = os.path.join(LOG_DIR, 'cpu_%s.csv' % today)
            fresh = not os.path.exists(path)
            f = open(path, 'a', newline='')
            w = csv.writer(f)
            if fresh:
                w.writerow(head)
            day = today
            # never the file just opened: with the clock behind (no time sync yet) it would sort as the oldest
            others = sorted(p for p in glob.glob(os.path.join(LOG_DIR, 'cpu_*.csv')) if p != path)
            for old in others[:-(KEEP_DAYS - 1)]:
                os.remove(old)
        busy = pct(c0, c1, 'cpu')
        row = [time.strftime('%Y-%m-%d %H:%M:%S'), busy, round(100.0 - busy, 1), round(os.getloadavg()[0], 2)]
        row += [pct(c0, c1, 'cpu%d' % i) for i in range(n)]
        used = []
        for pid, (name, secs, core) in p1.items():
            before = p0[pid][1] if pid in p0 else 0.0
            # a process first seen now is counted from its start; a reused pid shows as less time than before
            used.append((100.0 * (secs - before if secs >= before else secs) / (t1 - t0), pid, name, core))
        for cpu, pid, name, core in sorted(used, reverse=True)[:TOP_N]:
            row += [label(pid, name), round(cpu, 1), core] if cpu >= 0.5 else ['', '', '']
        w.writerow(row)
        f.flush()
        os.fsync(f.fileno())
        c0, p0, t0 = c1, p1, t1


if __name__ == '__main__':
    main()
