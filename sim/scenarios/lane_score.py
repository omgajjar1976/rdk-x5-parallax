#!/usr/bin/env python3
"""How well a drive kept its lane (scoring only, from ground truth):  scenarios/lane_score.py data/drive/<run> [...]
Offset = distance of a point of the car from the true centre of its route's lane, left positive. The route is the city
test route: one lap of the inner lane, straight on at every junction."""

import json
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lane_truth import NET, lanes, route  # noqa: E402

HALF_LANE, HALF_CAR, FRONT_M = 2.69, 1.07, 3.85


# the city test route: one lap, straight on at every junction (inner lane), back to the start of the first straight
LOOP = ['1', '-2', '3', '-4', '-5', '-6', '-7', '-0', '1']


def route_path():
    via = {
        (c.get('from'), c.get('to')): c.get('via')
        for c in ET.parse(NET).getroot().iter('connection')
        if c.get('fromLane') == '1' and c.get('toLane') == '1'
    }
    ids = []
    for a, b in zip(LOOP, LOOP[1:]):
        ids += [f'{a}_1', via[a, b]]
    return route(ids, lanes(0.1))


def offset(path, p):
    i = int(np.argmin(np.hypot(*(path - p).T)))
    a, b = path[max(i - 3, 0)], path[min(i + 3, len(path) - 1)]
    t = (b - a) / np.linalg.norm(b - a)
    return float(t[0] * (p[1] - path[i][1]) - t[1] * (p[0] - path[i][0])), i


def score(run, path):
    G = [json.loads(l) for l in open(run + '/gt.jsonl') if l.endswith('\n')]
    out = {'rear': [], 'front': []}
    far = 0
    for g in G:
        if g['v'] < 0.3:
            continue
        pos, head = np.array([g['x'], g['y']]), np.array([np.cos(g['yaw']), np.sin(g['yaw'])])
        for name, ahead in (('rear', 0.0), ('front', FRONT_M)):
            d, i = offset(path, pos + ahead * head)
            if 0 < i < len(path) - 1:
                out[name].append(d)
                far = max(far, i)
    print(
        f'{run}: travelled to route point {far * 0.1:.0f} of {len(path) * 0.1:.0f} m | ends at x {G[-1]["x"]:.1f} y {G[-1]["y"]:.1f}'
    )
    for name, d in out.items():
        d = np.abs(d)
        print(
            f'  {name:5s} axle/end offset: median {np.median(d):.2f} m | p95 {np.percentile(d, 95):.2f} | max {d.max():.2f} | '
            f'wheels over a line (offset > {HALF_LANE - HALF_CAR:.2f} m): {100 * np.mean(d > HALF_LANE - HALF_CAR):.1f} % of moving frames'
        )


if __name__ == '__main__':
    P = route_path()
    for r in sys.argv[1:]:
        score(r.rstrip('/'), P)
