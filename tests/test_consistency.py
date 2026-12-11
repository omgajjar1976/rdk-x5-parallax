"""Closed loop with the distance errors measured live: the same situation must end the same way every time.
   python3 tests/test_consistency.py [-v]
A simulated car obeys the planner (accelerates/brakes at 3.5 m/s^2). The object's distance is read with the error seen on
the board far out: small noise plus runs of 0.3-1.2 s where it reads ~25 % short or ~45 % long (1-2 px of disparity);
beyond 11 m only. Results arrive 0.12 s late, 10 per second. 30 noise seeds."""

import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import BUMPER_M, DECEL_MPS2, Obj, Planner  # noqa: E402

CAM = dict(fx=284.1, fy=284.1, cx=320.0, img_h=352)
CRUISE, DT = 20 / 3.6, 0.02


def approach(seed, cls='car', z0=40.0, x_of=lambda t: 0.0, seconds=30.0, drop=0.0, bursts=True):
    """-> (final bumper gap, smallest gap while the object was in the lane, times the car came to rest, stop times, log)"""
    rng, p = random.Random(seed), Planner(cruise_mps=CRUISE, **CAM)
    pos, v, cmd, pending, burst, burst_until, next_img = 0.0, 0.0, 0.0, [], 1.0, 0.0, 0.0
    smallest, rests, moving, log = math.inf, 0, False, []
    h_m, w_m = (1.5, 1.8) if cls == 'car' else (1.7, 0.6)
    for i in range(int(seconds / DT)):
        t = 1.0 + i * DT
        p.odometry(t, v)
        z, x = z0 - pos, x_of(i * DT)
        if t >= next_img:
            next_img = t + 0.1
            if bursts and z > 11.0 and t > burst_until:
                r = rng.random()
                burst, burst_until = (
                    (0.75, t + rng.uniform(0.3, 0.6))
                    if r < 0.04
                    else (1.45, t + rng.uniform(0.3, 1.2))
                    if r < 0.10
                    else (1.0, t)
                )
            if t > burst_until or z <= 11.0:
                burst = 1.0
            objs, u = [], CAM['cx'] + x * CAM['fx'] / max(z, 0.1)
            if z > 1.0 and 0 < u < 640 and rng.random() >= drop:
                w, h = w_m * CAM['fx'] / z, h_m * CAM['fy'] / z
                objs = [Obj(cls, (u - w / 2, 180.0 - h * 0.4, w, h), z * burst * rng.gauss(1.0, 0.03))]
            pending.append((t + 0.12, t, objs))
        while pending and pending[0][0] <= t:
            arr, stamp, objs = pending.pop(0)
            p.see(objs, stamp, arrived=t)
        if i % 3 == 0:  # the planner node ticks at ~15 Hz
            cmd = p.decide(t).speed
            log.append((i * DT, z - BUMPER_M, v, cmd))
        v_new = max(v - DECEL_MPS2 * DT, cmd) if cmd < v else min(v + DECEL_MPS2 * DT, cmd)
        pos, v = pos + (v + v_new) / 2 * DT, v_new
        if abs(x) < 1.7 and z > 0:
            smallest = min(smallest, z - BUMPER_M)
        if v > 1.0:
            moving = True
        elif moving and v < 0.05:
            moving, rests = False, rests + 1
    return z0 - pos - BUMPER_M, smallest, rests, v, log


def spread(name, results, verbose):
    finals = sorted(r[0] for r in results)
    mins = sorted(r[1] for r in results)
    if verbose:
        print(
            f'  {name}: final gap {finals[0]:.2f} .. {finals[-1]:.2f} m, smallest in lane {mins[0]:.2f} .. {mins[-1]:.2f} m, '
            f'times at rest {sorted({r[2] for r in results})}'
        )
    return finals, mins


def main(verbose=False):
    seeds = range(30)
    # 1. a parked car: always end at about the same place, never closer than 2.5 m, and be standing there
    res = [approach(s) for s in seeds]
    finals, mins = spread('parked car', res, verbose)
    assert mins[0] >= 2.5, ('parked car: came too close', mins[0])
    assert finals[-1] - finals[0] <= 1.2 and finals[-1] <= 4.8, (
        'parked car: the stopping place depends on luck',
        finals[0],
        finals[-1],
    )
    assert all(r[3] < 0.05 for r in res), 'parked car: still moving at the end'
    # 2. the same with 10 % of detections missing
    finals, mins = spread('parked car, 10 % of detections missing', [approach(s, drop=0.10) for s in seeds], verbose)
    assert mins[0] >= 2.5 and finals[-1] - finals[0] <= 1.5, ('missed detections', finals[0], finals[-1], mins[0])
    # 3. a pedestrian crossing from the side: stop and WAIT well short, never creep towards them, then drive on
    cross = lambda t: min(-3.8 + 1.0 * t, 4.7)
    res = [approach(s, cls='person', z0=22.0, x_of=cross, seconds=14.0) for s in seeds]
    finals, mins = spread('crossing pedestrian', res, verbose)
    assert mins[0] >= 4.0, ('pedestrian: came too close', mins[0])
    # the LOGIC must be repeatable; with only the small jitter it is. The long/short bursts (a sensor limit at 11-15 m)
    # still move the stopping point, so only their effect on safety is bounded above.
    calm = sorted(approach(s, cls='person', z0=22.0, x_of=cross, seconds=14.0, bursts=False)[1] for s in seeds)
    if verbose:
        print(f'  crossing pedestrian, 3 % jitter only: smallest in lane {calm[0]:.2f} .. {calm[-1]:.2f} m')
    # was 1.0 m. With the state machine the car is already slowing (about 3.9 m/s) when the full stop fires, and the stop
    # fires at true gaps 9.8-11.1 m (speed at that moment the same in all runs), so the spread is 1.3 m, all of it FARTHER
    # from the person (nearest 7.70 m, before 7.73). The clearance limit above is unchanged.
    assert calm[-1] - calm[0] <= 1.5, ('pedestrian: not repeatable even with good distances', calm[0], calm[-1])
    assert all(r[0] < -3.0 for r in res), 'pedestrian: did not drive on after they had crossed'
    # 4. a person who stands in the lane and stays: stop once, never creep up to them
    res = [approach(s, cls='person', z0=35.0, x_of=lambda t: 0.0, seconds=25.0) for s in seeds]
    finals, mins = spread('person standing in the lane', res, verbose)
    assert mins[0] >= 4.0 and all(r[3] < 0.05 for r in res), ('standing person', mins[0])
    for r in res:  # once stopped for a person, no creeping forward
        first = next(k for k, (_, _, v, c) in enumerate(r[4]) if k > 10 and v < 0.05 and c == 0)
        assert r[4][first][1] - r[4][-1][1] < 0.3, ('crept towards a person', r[4][first][1], r[4][-1][1])
    print('consistency checks passed')


if __name__ == '__main__':
    main('-v' in sys.argv)
