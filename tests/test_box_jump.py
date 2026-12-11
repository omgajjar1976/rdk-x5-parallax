"""Recorded: while a vehicle passes behind the parked car, the car's box jumps from 22 to 32-39 px tall for a few results.
The size check then pulled the car 3-12 m closer than it was and the planner braked fully.   python3 tests/test_box_jump.py [-v]"""

import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import Obj, Planner  # noqa: E402

# how far short of the truth the used gap may be, 13.2-14.9 s. 4.0 m, not less: in run 171826 the stereo readings
# themselves are about 2.7 m short around 14 s (13.3 for a true 16.0 from the camera) and the 1 s nearer-quarter rule
# follows them (3.7 m short) - not the box jump. Without the fix: 4.5 and 5.5 m short, with full brakes.
SHORT_LIMIT_M = 4.0
bad = []
for run in ('173222', '171826'):
    r = json.load(open(os.path.join(os.path.dirname(__file__), 'data', f'box_jump_run{run}.json')))
    p = Planner(284.109, 284.109, 320.0, 352, 20 / 3.6, cy=176.0)
    events = sorted(
        [(t, 0, v) for t, v in r['speed']]
        + [(d['arrived'], 1, d) for d in r['det']]
        + [(t, 2, g) for t, g in r['ticks']],
        key=lambda e: e[:2],
    )
    worst, brakes = (0.0, None), []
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
            if 13.2 <= t <= 14.9:
                if x - d.gap > worst[0]:
                    worst = (x - d.gap, (t, round(d.gap, 2), x))
                if d.reason == 'brake':
                    brakes.append(t)
    if '-v' in sys.argv:
        print(
            f'  run {run}: gap used at most {worst[0]:.2f} m short of the truth (at t, used, true {worst[1]}); full-brake ticks {len(brakes)}'
        )
    if worst[0] > SHORT_LIMIT_M or brakes:
        bad.append((run, round(worst[0], 2), len(brakes)))
assert not bad, ('box jump pulls the car closer (run, m short, brake ticks)', bad)
print('box jump checks passed')
