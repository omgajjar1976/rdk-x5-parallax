#!/usr/bin/env python3
"""The Stage 2 targets from saved runs.   python3 tools/targets_report.py <suite folder> [more suite folders]
T1 depth error per box (runs made with DEPTH_CHECK), T4 image-to-command delay, T5 stopping gap at the crossing, T6 following time gap."""

import bisect
import json
import math
import pathlib
import re
import sys

SIM = pathlib.Path(__file__).resolve().parent.parent / 'sim'
FRONT_M, BUMPER_M, SETTLE_S = 3.85, 2.13, 10.0  # BUMPER_M: from the camera to the car's front


def rows(path):
    return [json.loads(line) for line in open(path) if line.strip()] if path.exists() else []


def at(items, q):
    items = sorted(items)
    return items[min(int(len(items) * q), len(items) - 1)]


def local(g, a):
    dx, dy = a['x'] - g['x'], a['y'] - g['y']
    return dx * math.cos(g['yaw']) + dy * math.sin(g['yaw']), -dx * math.sin(g['yaw']) + dy * math.cos(g['yaw'])


def main(suites):
    crossing, follow, delay, delay_sim, depth = [], {}, [], [], []
    for suite in suites:
        for name, folder in re.findall(
            r'== (\w+)\s+\(\d+ s wall, (\S+)\)', (pathlib.Path(suite) / 'report.txt').read_text()
        ):
            run = SIM / 'data' / 'drive' / folder
            gt = rows(run / 'gt.jsonl')
            for r in rows(run / 'latency.jsonl'):
                delay.append(r['wall_ms'])
                delay_sim.append(r['sim_ms'])
            depth += rows(run / 'depth.jsonl')
            if name == 'zebra':
                gaps, touched = [], False
                for g in gt:
                    for a in g['actors']:
                        if a['id'] != 'HIL_PED_ZEBRA':
                            continue
                        ahead, left = local(g, a)
                        if g['v'] < 0.2 and abs(left) < 2.2 and 0 < ahead < 40:
                            gaps.append(ahead - FRONT_M)
                        touched |= g['v'] > 0.3 and -1.5 <= ahead <= FRONT_M + 0.3 and abs(left) <= 1.37
                crossing.append((min(gaps) if gaps else None, touched))
            if name.startswith('follow'):  # the only other vehicle is the lead: its boxes' true depth is the gap
                ts = [g['t'] for g in gt]
                start, times, speeds = None, [], []
                for r in rows(run / 'depth.jsonl'):
                    if r['cls'] not in ('car', 'truck', 'bus') or r['true'] > 60:
                        continue
                    v = gt[min(bisect.bisect_right(ts, r['t']), len(gt)) - 1]['v']
                    if v > 1.5:
                        start = r['t'] if start is None else start
                        if r['t'] > start + SETTLE_S:
                            times.append((r['true'] - BUMPER_M) / v)
                            speeds.append(v)
                if times:
                    follow.setdefault(name, []).append((times, speeds))
    if depth:
        for lo, hi, limit in ((2, 5, 3), (5, 10, 8), (10, 20, None)):
            e = [abs(r['z'] - r['true']) / r['true'] * 100 for r in depth if lo <= r['true'] < hi]
            if e:
                print(
                    f'T1 depth {lo}-{hi} m: median AbsRel {at(e, 0.5):.1f} %, 90th {at(e, 0.9):.1f} % over {len(e)} boxes'
                    + (f' (target <= {limit} %)' if limit else '')
                )
    if delay:
        print(
            f'T4 image to command, p95: {at(delay_sim, 0.95):.0f} ms simulator time, {at(delay, 0.95):.0f} ms wall, {len(delay)} commands (target <= 150 ms)'
        )
    if crossing:
        ok = [g for g, touched in crossing if g is not None and g >= 2 and not touched]
        gaps = [g for g, _ in crossing if g is not None]
        print(
            f'T5 crossing: {len(ok)}/{len(crossing)} runs stopped with a gap of 2 m or more and no contact; gaps {min(gaps):.1f}-{max(gaps):.1f} m'
        )
    for name, runs in follow.items():
        times = [t for ts, _ in runs for t in ts]
        speeds = [v for _, vs in runs for v in vs]
        inside = sum(1.6 <= t <= 2.4 for t in times) / len(times) * 100
        print(
            f'T6 {name}: time gap median {at(times, 0.5):.2f} s (10-90th {at(times, 0.1):.2f}-{at(times, 0.9):.2f}) at {at(speeds, 0.5):.1f} m/s, {inside:.0f} % within 1.6-2.4 s, {len(runs)} runs'
        )


if __name__ == '__main__':
    main(sys.argv[1:])
