#!/usr/bin/env python3
"""What the board is doing while the car drives: CPU per core and per process, memory, BPU, temperatures, clocks, network.

Sample on the board for the length of a drive (start it from the laptop just before the drive), then summarise on the laptop:
  ssh rdk python3 - sample 700 < tools/board_bench.py > benchmarks/data/board_load.jsonl
  python3 tools/board_bench.py report benchmarks/data/board_load.jsonl [sim/data/drive/<run>/latency.jsonl ...]
One JSON line a second; nothing is written on the board. hrut_somstatus's text is kept as it is (its layout differs between images)."""

import json
import os
import re
import subprocess
import sys
import time

NODES = re.compile(r'component_container|planner|stereo_yolo|safety|odometry|hil_input|dnn|mipi')


def read(path):
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return ''


def cores():
    """{cpu: (busy ticks, all ticks)}"""
    out = {}
    for line in read('/proc/stat').splitlines():
        name, *ticks = line.split()
        if name.startswith('cpu'):
            t = [int(x) for x in ticks[:8]]
            out[name] = (sum(t) - t[3] - t[4], sum(t))  # less idle and waiting for the disk
    return out


def processes():
    """{pid: (command, cpu ticks, resident MB)} of the car's processes."""
    out = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        cmd = read(f'/proc/{pid}/cmdline').replace('\0', ' ')
        first = cmd.split(' ', 1)[0]
        if not cmd or not NODES.search(cmd) or os.path.basename(first) in ('bash', 'sh', 'zsh', 'timeout', 'sudo'):
            continue
        stat = read(f'/proc/{pid}/stat').rsplit(')', 1)[-1].split()
        rss = re.search(r'VmRSS:\s+(\d+)', read(f'/proc/{pid}/status'))
        if len(stat) > 12 and rss:
            name = re.search(r'__node:=(\S+)', cmd)
            out[pid] = (name.group(1) if name else os.path.basename(first), int(stat[11]) + int(stat[12]), int(rss.group(1)) / 1024)
    return out


def somstatus():
    try:
        r = subprocess.run(['sudo', '-n', 'hrut_somstatus'], capture_output=True, text=True, timeout=5)
        return r.stdout if r.returncode == 0 else ''
    except (OSError, subprocess.TimeoutExpired):
        return ''


def sample(seconds, every=1.0):
    hz = os.sysconf('SC_CLK_TCK')
    before, procs, t0 = cores(), processes(), time.time()
    end = t0 + seconds
    while time.time() < end:
        time.sleep(every)
        now, after, plist = time.time(), cores(), processes()
        dt, t0 = now - t0, now
        cpu = {k: round(100 * (b - before[k][0]) / max(a - before[k][1], 1), 1) for k, (b, a) in after.items()}
        mem = {k: int(v.split()[0]) // 1024 for k, v in (x.split(':', 1) for x in read('/proc/meminfo').splitlines())}
        temps = {}
        for i in range(12):
            raw = read(f'/sys/class/thermal/thermal_zone{i}/temp').strip()
            if raw:
                temps[read(f'/sys/class/thermal/thermal_zone{i}/type').strip() or str(i)] = int(raw) / 1000
        freq = {str(i): int(v) // 1000 for i in range(16) if (v := read(f'/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_cur_freq').strip())}
        net = {}
        for dev in os.listdir('/sys/class/net'):
            if dev != 'lo':
                net[dev] = [int(read(f'/sys/class/net/{dev}/statistics/{d}_bytes') or 0) for d in ('rx', 'tx')]
        print(
            json.dumps(
                dict(
                    t=round(now, 2),
                    cpu=cpu,
                    mem_total_mb=mem.get('MemTotal'),
                    mem_used_mb=mem.get('MemTotal', 0) - mem.get('MemAvailable', 0),
                    temp_c=temps,
                    freq_mhz=freq,
                    net_bytes=net,
                    # percent of one core
                    procs=[
                        [name, pid, round(100 * (ticks - procs[pid][1]) / hz / dt, 1), round(rss, 1)]
                        for pid, (name, ticks, rss) in plist.items()
                        if pid in procs
                    ],
                    som=somstatus(),
                )
            ),
            flush=True,
        )
        before, procs = after, plist


def q(values, share):
    v = sorted(values)
    return v[min(int(share * len(v)), len(v) - 1)] if v else float('nan')


def line(name, values, unit):
    if values:
        print(f'| {name} | {sum(values) / len(values):.1f} | {q(values, 0.95):.1f} | {max(values):.1f} | {unit} |')


def report(load, latencies):
    rows = [json.loads(x) for x in open(load) if x.startswith('{')]
    if not rows:
        sys.exit(f'{load}: no samples')
    print(f'{len(rows)} samples over {rows[-1]["t"] - rows[0]["t"]:.0f} s\n')
    print('| what | mean | p95 | max | unit |\n|---|---|---|---|---|')
    for core in sorted(rows[0]['cpu']):
        line(f'CPU {"all cores" if core == "cpu" else core}', [r['cpu'][core] for r in rows if core in r['cpu']], '%')
    line('memory used', [r['mem_used_mb'] for r in rows], f'MB of {rows[0]["mem_total_mb"]}')
    for zone in rows[0]['temp_c']:
        line(f'temperature {zone}', [r['temp_c'][zone] for r in rows if zone in r['temp_c']], 'deg C')
    line('CPU clock, slowest core', [min(r['freq_mhz'].values()) for r in rows if r['freq_mhz']], 'MHz')
    names = sorted({p[0] for r in rows for p in r['procs']})
    for name in names:
        line(f'{name} CPU', [sum(p[2] for p in r['procs'] if p[0] == name) for r in rows], '% of one core')
        line(f'{name} memory', [sum(p[3] for p in r['procs'] if p[0] == name) for r in rows if any(p[0] == name for p in r['procs'])], 'MB')
    for dev in rows[0]['net_bytes']:
        for i, way in enumerate(('received', 'sent')):
            rates = [
                (b['net_bytes'][dev][i] - a['net_bytes'][dev][i]) * 8 / 1e6 / (b['t'] - a['t'])
                for a, b in zip(rows, rows[1:])
                if dev in a['net_bytes'] and dev in b['net_bytes'] and b['t'] > a['t']
            ]
            if rates and max(rates) > 0.1:
                line(f'{dev} {way}', rates, 'Mbit/s')
    bpu = [int(m.group(1)) for r in rows if (m := re.search(r'^\s*bpu0?\b.*?(\d+)\s*$', r['som'], re.M))]
    line('BPU load', bpu, '%')
    if not bpu:
        print('\nBPU load not read: look at the "som" text of a sample and fit the pattern to it.')
    print('\nfirst hrut_somstatus sample:\n' + rows[len(rows) // 2]['som'])
    ms = [json.loads(x)['wall_ms'] for path in latencies for x in open(path) if x.startswith('{')]
    if ms:
        print(f'image to command, {len(ms)} commands (standing and moving): median {q(ms, 0.5):.0f} ms, p95 {q(ms, 0.95):.0f} ms')


if __name__ == '__main__':
    if len(sys.argv) >= 3 and sys.argv[1] == 'sample':
        sample(float(sys.argv[2]))
    elif len(sys.argv) >= 3 and sys.argv[1] == 'report':
        report(sys.argv[2], sys.argv[3:])
    else:
        sys.exit(__doc__)
