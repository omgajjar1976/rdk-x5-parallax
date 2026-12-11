"""A person walking in front of a car makes the stereo inside the CAR's box measure the PERSON. That is fine while it
lasts (near side), but the planner used to REMEMBER it (box-size cap, standing hold) and stayed 10-15 m short for as long
as the car stood: board random seeds 40 and 43, laptop seed 43.   python3 tests/test_covered_car.py [-v]"""

import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import BUMPER_M, Obj, Planner  # noqa: E402

say = (lambda *a: print(*a)) if '-v' in sys.argv else (lambda *a: None)


def new():
    return Planner(284.109, 284.109, 320.0, 352, 20 / 3.6, cy=176.0)


bad = []
# 1. recorded: after the person has passed, the planner must not stay far short of the real vehicle
for r in json.load(open(os.path.join(os.path.dirname(__file__), 'data', 'covered_car_runs.json'))):
    p, short, n = new(), [], 0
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
            car_gaps = [z - BUMPER_M for c, _, z in p.seen if c in ('car', 'truck', 'bus')]  # the VEHICLE, not a person
            if t >= 7.0 and x is not None and x > 18 and car_gaps:  # the person has left the car's box
                n += 1
                if min(car_gaps) < 0.6 * x - 1.0:
                    short.append((round(t, 2), round(min(car_gaps), 1), x))
    say(
        f'  {r["run"]}: {len(short)} of {n} ticks far short'
        + (f', worst {min(short, key=lambda s: s[1])}' if short else '')
    )
    if n < 10 or len(short) > 0.05 * n:
        bad.append((r['run'], len(short), n))


# synthetic scenes, car standing. box = (x, y, w, h); a person in front reaches lower in the picture
def feed(frames, speed=0.0):
    p, t, gaps = new(), 1.0, []
    for objs in frames:
        p.odometry(t, speed)
        p.see(objs, t, arrived=t)
        p.decide(t)
        near = [z for c, _, z in p.seen if c == 'car']
        gaps.append(min(near) if near else None)
        t += 0.07
    return gaps


def car(z, box=(310, 178, 20, 15)):
    return Obj('car', box, z)


person = Obj('person', (305, 172, 22, 48), 11.0)
# 2. while covered, the car's distance is never given as farther than that reading says
g = feed([[car(25.0)]] * 15 + [[car(12.0), person]] * 8)
say('  covered: car given at', round(max(g[15:]), 1), 'm at most')
if not all(x is not None and x <= 12.0 + 1e-9 for x in g[15:]):
    bad.append(('covered reading ignored', g[15:]))
# 3. afterwards the clean readings count again
g = feed([[car(25.0)]] * 15 + [[car(12.0), person]] * 8 + [[car(25.0)]] * 12)
say('  after: car back at', round(g[-1], 1), 'm')
if not g[-1] > 22.0:
    bad.append(('memory of the covered reading', g[-1]))
# 4. a car that is covered from the first sighting is still there at once, and its clean readings count afterwards
g = feed([[car(12.0), person]] * 8 + [[car(25.0)]] * 12)
say('  born covered:', round(g[0], 1), 'then', round(g[-1], 1), 'm')
if not (g[0] is not None and g[0] <= 12.0 and g[-1] > 22.0):
    bad.append(('born covered', g[0], g[-1]))
# 5. a car that is REALLY near, with a person in front of it, stays near while covered and after
big = (260, 170, 120, 70)
close = Obj('person', (270, 168, 40, 130), 4.0)
g = feed([[car(7.0, big)]] * 10 + [[car(6.8, big), close]] * 8 + [[car(7.0, big)]] * 10)
say('  really near: between', round(min(x for x in g if x), 1), 'and', round(max(x for x in g if x), 1), 'm')
if not all(x is not None and x < 7.5 for x in g):
    bad.append(('near car lost', g))
# 6. nothing covering it: a really short reading is still remembered as before (standing: the distance may not grow)
g = feed([[car(12.0)]] * 20 + [[car(25.0)]] * 6)
say('  not covered, held:', round(g[-1], 1), 'm')
if not g[-1] < 14.0:
    bad.append(('standing hold lost', g[-1]))
assert not bad, bad
print('covered car checks passed')
