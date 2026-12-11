"""A box that suddenly gets TALLER but not wider (something behind merges into it) must not pull the distance near through
the box-size cap. Recorded: two full brakes approaching the parked car (board, 2026-11-28).   python3 tests/test_tall_box.py [-v]"""

import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import Obj, Planner  # noqa: E402

say = (lambda *a: print(*a)) if '-v' in sys.argv else (lambda *a: None)


def new():
    return Planner(284.109, 284.109, 320.0, 352, 20 / 3.6, cy=176.0)


bad = []
for r in json.load(open(os.path.join(os.path.dirname(__file__), 'data', 'tall_box_runs.json'))):
    p, brakes = new(), []
    events = sorted(
        [(t, 0, v) for t, v in r['speed']]
        + [(d['arrived'], 1, d) for d in r['det']]
        + [(t, 2, None) for t in r['ticks']],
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
            if t >= r['at'] - 0.4 and d.reason == 'brake':
                brakes.append((round(t, 2), round(d.gap, 1)))
    say(f'  {r["run"]}: full-brake ticks near {r["at"]}: {brakes[:3]}')
    if brakes:
        bad.append((r['run'], brakes[0]))


def last_distance(frames, speed):
    """frames: (box, stereo z). Returns the planner's distance for the last result."""
    p, t = new(), 1.0
    for box, z in frames:
        p.odometry(t, speed)
        p.see([Obj('car', box, z)], t, arrived=t)
        p.decide(t)
        t += 0.07
    return min(s[2] for s in p.seen)


car = lambda w, h, x=None: (int(320 - w / 2) if x is None else x, 200 - h, w, h)
# stereo really says near: believed, whatever the shape does (the limit only touches the box-size cap)
z = last_distance([(car(30, 22), 20.0)] * 30 + [(car(30, 36), 8.0)] * 8, 5.0)
say('  tall box AND stereo says 8 m:', round(z, 1))
if not z < 9.0:
    bad.append(('near stereo reading ignored', z))
# a car really coming closer grows in both directions: the size cap keeps working on a stereo reading that sticks far
grow = [(car(int(30 * k), int(22 * k)), 20.0) for k in [1 + 0.04 * i for i in range(30)]]
z = last_distance(grow, 5.0)
say('  grows in both directions, stereo stuck at 20 m:', round(z, 1))
if not z < 16.0:
    bad.append(('size cap lost for a real approach', z))
# cut off at the picture edge: the width says nothing, so the height cap stays as it was
edge = [((300, 178, 340, 22), 20.0)] * 20 + [
    ((300, 166, 340, 34), 20.0)
] * 8  # reaches the right edge, partly in the lane
z_edge = last_distance(edge, 5.0)
say('  at the picture edge:', round(z_edge, 1))
if not z_edge < 16.0:
    bad.append(('edge box limited by width', z_edge))
assert not bad, bad
print('tall box checks passed')
