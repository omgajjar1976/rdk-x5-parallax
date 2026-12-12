#!/usr/bin/env python3
"""Every box's distance beside the simulator's true depth, and the time gap behind a lead car, from suites run with DEPTH_CHECK=1.
python3 benchmarks/sim_distance_extract.py <suite folder> ...  ->  benchmarks/data/sim_distance_<mmdd>.json"""

import bisect
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
BUMPER_M, SETTLE_S = 2.13, 10.0  # camera to the car's front; the following gap is taken once the car has been moving this long


def rows(path):
    return [json.loads(line) for line in open(path) if line.startswith('{')] if path.exists() else []


def main(suites):
    boxes, follow = [], []
    for suite in suites:
        text = (pathlib.Path(suite) / 'report.txt').read_text()
        for name, folder in re.findall(r'== (\w+)\s+\(\d+ s wall, (\S+)\)', text):
            run = ROOT / 'sim' / 'data' / 'drive' / folder
            depth = rows(run / 'depth.jsonl')
            boxes += [[r['cls'], r['z'], r['true']] for r in depth]
            if name != 'follow_acc':  # the one drive long enough to settle behind the lead
                continue
            gt = rows(run / 'gt.jsonl')
            ts, start = [g['t'] for g in gt], None
            for r in depth:
                if r['cls'] not in ('car', 'truck', 'bus') or r['true'] > 60:
                    continue
                v = gt[max(bisect.bisect_right(ts, r['t']) - 1, 0)]['v']
                if v > 1.5:
                    start = r['t'] if start is None else start
                    if r['t'] > start + SETTLE_S:
                        follow.append([round(r['t'], 2), round((r['true'] - BUMPER_M) / v, 2), round(v, 2)])
    out = ROOT / 'benchmarks' / 'data' / f'sim_distance_{pathlib.Path(suites[0]).name[:4]}.json'
    out.write_text(json.dumps(dict(boxes=boxes, follow=follow), separators=(',', ':')))
    for lo, hi in ((2, 5), (5, 10), (10, 20)):
        e = sorted(abs(z - t) / t * 100 for _, z, t in boxes if lo <= t < hi)
        print(f'{lo}-{hi} m: n {len(e)}, median {e[len(e) // 2]:.1f} %, 90th {e[int(len(e) * 0.9)]:.1f} %')
    third = len(follow) // 3
    for part in (follow[:third], follow[third:2 * third], follow[2 * third:]):
        g = sorted(x[1] for x in part)
        print(f'follow t {part[0][0]}-{part[-1][0]} s: median gap {g[len(g) // 2]:.2f} s')
    g = sorted(x[1] for x in follow)
    print('follow all', len(g), 'median', g[len(g) // 2], '10-90', g[int(len(g) * 0.1)], g[int(len(g) * 0.9)],
          'speed', sorted(x[2] for x in follow)[len(g) // 2])


if __name__ == '__main__':
    main(sys.argv[1:])
