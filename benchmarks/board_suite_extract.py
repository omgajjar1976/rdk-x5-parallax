#!/usr/bin/env python3
"""One record of a board-in-the-loop suite run, from its drive folders (sim/data/drive/*, not in git).
python3 benchmarks/board_suite_extract.py sim/data/suite/1210_233315/report.txt  ->  benchmarks/data/board_suite_<mmdd>.json
More reports may follow as report.txt:name,name: those drives take the place of the first report's drives of the same name (a re-run)."""

import bisect
import json
import math
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
PERF = re.compile(r'([\d.]+) fps \| yolo ([\d.]+) ms, stereo ([\d.]+) ms, total ([\d.]+) ms, frame age ([\d.]+) ms')


def rows(path):
    for line in path.read_text().splitlines():
        try:
            yield json.loads(line)
        except ValueError:
            pass


def drive(name, folder):
    gt, plan = list(rows(folder / 'gt.jsonl')), list(rows(folder / 'planner.jsonl'))
    t = [r['t'] for r in gt]
    v = [r['v'] for r in gt]
    latency = []  # [image to command, wall ms; car's speed at that image, m/s]
    for r in rows(folder / 'latency.jsonl'):
        i = min(bisect.bisect_left(t, r['image']), len(t) - 1)
        latency.append([r['wall_ms'], round(v[i], 2)])
    perf = [[float(x) for x in m.groups()] for m in PERF.finditer((folder / 'board.log').read_text(errors='replace'))]
    states, reasons = {}, {}
    for r in plan:
        states[r['state']] = states.get(r['state'], 0) + 1
        reasons[r['reason']] = reasons.get(r['reason'], 0) + 1
    return dict(
        name=name,
        sim_s=round(t[-1], 1),
        metres=round(sum(math.hypot(b['x'] - a['x'], b['y'] - a['y']) for a, b in zip(gt, gt[1:])), 1),
        frames=len(gt),
        path=[[round(r['x'], 1), round(r['y'], 1)] for r in gt[::8]],  # true position, about twice a second
        latency=latency,
        perf=perf,  # [results/s, yolo ms, stereo ms, total ms, frame age ms], one row every 2 s
        states=states,
        reasons=reasons,
    )


def found(report):
    return re.findall(r'^== (\w+)\s+\(\d+ s wall, (\S+)\)', pathlib.Path(report).read_text(), re.M)


def main(report, *reruns):
    folders = found(report)
    for rerun in reruns:
        path, names = rerun.split(':')
        again = {n: f for n, f in found(path) if n in names.split(',')}
        folders = [(n, again.get(n, f)) for n, f in folders]
    drives = [drive(name, ROOT / 'sim' / 'data' / 'drive' / folder) for name, folder in folders]
    out = ROOT / 'benchmarks' / 'data' / f'board_suite_{pathlib.Path(report).parent.name[:4]}.json'
    out.write_text(json.dumps(drives, separators=(',', ':')))
    med = lambda a: sorted(a)[len(a) // 2]
    p95 = lambda a: sorted(a)[int(len(a) * 0.95)]
    mv = [ms for d in drives for ms, v in d['latency'] if v > 0.1]
    st = [ms for d in drives for ms, v in d['latency'] if v <= 0.1]
    perf = [r for d in drives for r in d['perf']]
    print(out.name, out.stat().st_size, 'drives', len(drives), 'commands', len(mv) + len(st))
    print('moving', med(mv), p95(mv), 'standing', med(st), p95(st))
    for i, k in enumerate(['results/s', 'yolo', 'stereo', 'total', 'age']):
        print(k, med([r[i] for r in perf]), p95([r[i] for r in perf]))
    print('km', round(sum(d['metres'] for d in drives) / 1000, 2), 'sim min', round(sum(d['sim_s'] for d in drives) / 60, 1))
    states = {}
    for d in drives:
        for k, n in d['states'].items():
            states[k] = states.get(k, 0) + n
    print(states)


if __name__ == '__main__':
    main(*sys.argv[1:])
