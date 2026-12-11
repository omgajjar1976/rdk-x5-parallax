"""A track belongs to one KIND of object. Recorded: a car we were passing took over the track of a person who had crossed and
stood beside the road; the person got a new track without that memory, looked like walking in, and the car braked fully.
   python3 tests/test_track_class.py [-v]"""

import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import Obj, Planner  # noqa: E402


def new():
    return Planner(284.109, 284.109, 320.0, 352, 20 / 3.6, cy=176.0)


def tracks_after(first, second):
    p = new()
    p.see([Obj(first, (500, 180, 80, 100), 5.0)], 1.0)
    p.see([Obj(second, (505, 182, 85, 96), 5.1)], 1.1)
    return len(p.tracks)


bad = []
for a, b, want in (
    ('person', 'car', 2),
    ('car', 'person', 2),
    ('car', 'truck', 1),
    ('truck', 'bus', 1),
    ('person', 'person', 1),
    ('bicycle', 'motorcycle', 1),
    ('car', 'motorcycle', 2),
):
    got = tracks_after(a, b)
    if got != want:
        bad.append(('tracks', a, b, got, want))

for run in ('195914', '201642'):
    r = json.load(open(os.path.join(os.path.dirname(__file__), 'data', f'passed_person_run{run}.json')))
    p, worst = new(), []
    events = sorted(
        [(t, 0, v) for t, v in r['speed']]
        + [(d['arrived'], 1, d) for d in r['det']]
        + [(t, 2, g) for t, g in r['ticks']],
        key=lambda e: e[:2],
    )
    for t, kind, x in events:
        if kind == 0:
            p.odometry(t, x)
        elif kind == 1:
            p.see(
                [Obj(c, tuple(b), float('nan') if z is None else z) for c, b, z in x['objs']],
                x['stamp'],
                arrived=x['arrived'],
            )
        elif p.odo:
            d = p.decide(t)
            if (
                r['window'][0] <= t <= r['window'][1] and d.reason == 'brake' and x > 15
            ):  # nothing within 15 m of us in truth
                worst.append((t, round(d.gap, 2), x))
    if '-v' in sys.argv:
        print(
            f'  run {run}: full-brake ticks while the truth is clear: {len(worst)}'
            + (f' (first at t, used gap, true {worst[0]})' if worst else '')
        )
    if worst:
        bad.append(('braked for a passed person', run, len(worst)))
assert not bad, bad
print('track class checks passed')
