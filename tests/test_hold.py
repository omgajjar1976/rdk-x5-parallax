"""A distance kept while standing must not trap the car (live, random seed 4): a person walking across hid most of the
parked car 24 m away, stereo inside the car's narrow box read the PERSON (4.69 m), and the planner kept that.
   python3 tests/test_hold.py [-v]"""

import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import BUMPER_M, Obj, Planner  # noqa: E402

CRUISE, TICK = 20 / 3.6, 1 / 15
CAR, HIDDEN = (311, 183, 19, 14), (317, 183, 12, 15)  # boxes as recorded: whole car, and what the person leaves


def run(frames, seconds):
    """Car standing. frames(t) -> objects of the result at t. -> [(t, command, gap)]; the car obeys (speed = command)."""
    p, t, nxt, v, out = Planner(284.1, 284.1, 320.0, 352, CRUISE), 1.0, 1.0, 0.0, []
    while t < 1.0 + seconds:
        p.odometry(t, v)
        if t >= nxt - 1e-9:
            nxt = t + 0.1
            p.see(frames(t - 1.0), t - 0.05, arrived=t)
        d = p.decide(t)
        v = d.speed
        out.append((round(t - 1.0, 2), d.speed, d.gap))
        t += TICK
    return out


def seed4(hidden_results):
    """0-3 s a person stands 2.4 m ahead of the bumper, the car far behind them; at 3.0 s the person hides most of the car
    for `hidden_results` results (read at the person's distance); at 3.5 s the person is gone and the car is whole again."""

    def frames(t):
        person = Obj('person', (300, 173, 40, 108), 4.5)
        if t < 3.0 - 1e-6:
            return [person, Obj('car', CAR, 24.1)]
        if t < 3.0 + 0.1 * hidden_results - 1e-6:
            return [person, Obj('car', HIDDEN, 4.69)]
        if t < 3.5:
            return [person, Obj('car', CAR, 24.1)]
        return [Obj('car', CAR, 24.1)]

    return run(frames, 12.0)


bad = []
for n in (1, 3):
    log = seed4(n)
    went = next((t for t, v, g in log if t > 3.5 and v > 0.3 and g > 12), None)
    if '-v' in sys.argv:
        print(
            f'  {n} hidden reading(s): person gone at 3.5 s, drives on (gap > 12 m) at {went}; gap at the end {log[-1][2]:.1f} m'
        )
    if went is None or went > 3.5 + 5.0:
        bad.append(('trapped', n, went, round(log[-1][2], 2)))

# a car that really stands close stays that way: 3.4 m ahead, 3 % jitter, and a 1.5 s run of readings 45 % too long
for seed in range(10):
    rng = random.Random(seed)
    z = 3.4 + BUMPER_M
    box = (320 - 0.9 * 284.1 / z, 180 - 0.6 * 284.1 / z, 1.8 * 284.1 / z, 1.5 * 284.1 / z)
    log = run(lambda t: [Obj('car', box, z * (1.45 if 4.0 <= t < 5.5 else 1.0) * rng.gauss(1, 0.03))], 12.0)
    moved = max(v for t, v, g in log if t > 1.0)
    if moved > 0:
        bad.append(('crept towards a real close car', seed, round(moved, 2)))
if '-v' in sys.argv:
    print(
        f'  real car 3.4 m ahead with a 1.5 s over-read: {sum(b[0].startswith("crept") for b in bad)} of 10 runs moved'
    )
assert not bad, ('held distance', bad)
print('held distance checks passed')
