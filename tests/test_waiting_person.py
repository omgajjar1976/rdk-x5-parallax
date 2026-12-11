"""A person who stops just BESIDE the lane without having crossed may step in at any moment (board random seed 56: the car
stopped for them, then sped up to 20 km/h past them; they walked on 3 m ahead of it and were hit).
Closed loop, person seen from the side.   python3 tests/test_waiting_person.py [-v]"""

import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import BUMPER_M, Obj, Planner  # noqa: E402

CRUISE, DT, F = 20 / 3.6, 0.02, 284.1
PASS_LIMIT = 1.5 + 0.3  # the passing speed, plus what the simulated car lags
SIDE_X, WALK = 4.7, 1.38  # the person starts this far right of the camera axis and walks at this speed
CONTACT_X = 1.07 + 0.3  # car half width + person radius


def drive(seed, stand_at=2.04, resume_gap=None, start_gap=17.5, cross_to=None, seconds=40.0):
    """Walks in from the side, stands at `stand_at` m from the axis; walks on when the bumper gap is <= resume_gap (None:
    never). cross_to: instead walk right across and stand on the other side there.
    -> dict(hit_speed or None, fastest speed while beside a not-yet-crossed person within 3.5 m ahead, passed, top speed
    between 3 and 12 m before the person, log)"""
    rng, p = random.Random(seed), Planner(F, F, 320.0, 352, CRUISE)
    pos, v, cmd, pend, nxt = 0.0, CRUISE, CRUISE, [], 0.0
    px, zp, walking, stood, resumed = SIDE_X, 35.0, False, False, False
    hit, beside_fast, near_top, passed, log = None, 0.0, 0.0, False, []
    for i in range(int(seconds / DT)):
        t = 1.0 + i * DT
        p.odometry(t, v)
        z = zp - pos  # camera to person, along the road
        gap = z - BUMPER_M
        walking = walking or gap <= start_gap
        if walking:
            if cross_to is not None:
                px = max(px - WALK * DT, -cross_to)
            elif not stood:
                px = max(px - WALK * DT, stand_at)
                stood = px <= stand_at + 1e-9
            elif resume_gap is not None and (resumed or gap <= resume_gap):
                resumed = True
                px = max(px - WALK * DT, -SIDE_X)
        if t >= nxt:
            nxt = t + 0.1
            objs = []
            if z > 0.6:
                zz = z * rng.gauss(1.0, 0.02)
                u0, u1 = 320 + F * (px - 0.3) / z, 320 + F * (px + 0.3) / z
                u0, u1 = max(u0, 0.0), min(u1, 639.0)
                if u1 - u0 > 4:  # (partly) in the picture
                    h = F * 1.7 / z
                    objs = [Obj('person', (u0, 176 - 0.45 * h, u1 - u0, h), zz)]
            pend.append((t + 0.12, t, objs))
        while pend and pend[0][0] <= t:
            _, stamp, objs = pend.pop(0)
            p.see(objs, stamp, arrived=t)
        if i % 3 == 0:
            d = p.decide(t)
            cmd = d.speed
            log.append((round(t, 2), round(gap, 2), round(px, 2), round(v, 2), d.reason))
        v_new = max(v - (4.0 if cmd == 0 else 2.5) * DT, cmd) if cmd < v else min(v + 2.5 * DT, cmd)
        pos, v = pos + (v + v_new) / 2 * DT, v_new
        if hit is None and abs(px) <= CONTACT_X and -4.9 <= gap <= 0.3 and v > 0.3:
            hit = v
        waiting_beside = cross_to is None and not resumed and stood and 0 <= gap <= 3.5
        if waiting_beside:
            beside_fast = max(beside_fast, v)
        if cross_to is not None and 3.0 <= gap <= 12.0:
            near_top = max(near_top, v)
        if gap < -5.0:
            passed = True
    return dict(hit=hit, beside=beside_fast, passed=passed, near_top=near_top, end_v=v, log=log)


bad = []
say = (lambda *a: print(*a)) if '-v' in sys.argv else (lambda *a: None)
SEEDS = range(10)

# 1. they walk on when the car is 3 to 8 m away: the car must be slow enough to stop - no contact
for g in (8.0, 6.0, 4.5, 3.5, 3.0):
    r = [drive(s, resume_gap=g) for s in SEEDS]
    hits = [x['hit'] for x in r if x['hit']]
    say(f'  walks on at {g} m: contact in {len(hits)} of 10' + (f' (at up to {max(hits):.1f} m/s)' if hits else ''))
    if hits:
        bad.append(('walks on', g, len(hits), round(max(hits), 2)))
# 2. they never move: the car passes (no waiting for ever) and is at walking pace beside them
r = [drive(s, resume_gap=None) for s in SEEDS]
say(
    f'  stays put: passed in {sum(x["passed"] for x in r)} of 10, fastest beside them {max(x["beside"] for x in r):.2f} m/s, '
    f'speed after passing {min(x["end_v"] for x in r):.2f} m/s'
)
if not (
    all(x['passed'] and not x['hit'] for x in r)
    and max(x['beside'] for x in r) <= PASS_LIMIT
    and min(x['end_v'] for x in r) > 4.0
):
    bad.append(
        (
            'stays put',
            sum(x['passed'] for x in r),
            round(max(x['beside'] for x in r), 2),
            round(min(x['end_v'] for x in r), 2),
        )
    )
# 3. they have CROSSED and stand on the other side, still in view: the car drives on at speed (earlier requirement)
r = [drive(s, cross_to=2.2, start_gap=20.0) for s in SEEDS]
say(
    f'  crossed and stands 2.2 m the other side: top speed 3-12 m before them {min(x["near_top"] for x in r):.2f}-{max(x["near_top"] for x in r):.2f} m/s'
)
if not all(x['passed'] and not x['hit'] and x['near_top'] >= 3.0 for x in r):
    bad.append(('crossed', [round(x['near_top'], 1) for x in r]))
# 4. someone standing well away from the lane (edge 4.4 m) changes nothing
r = [drive(s, stand_at=4.7, resume_gap=None) for s in SEEDS]
slowed = sum(any(e[4] != 'cruise' and e[0] > 2.0 for e in x['log']) for x in r)
say(f'  stands 4.7 m to the side: runs that slowed {slowed} of 10')
if slowed:
    bad.append(('far bystander slowed', slowed))
# 5. a dive 1 m ahead cannot be stopped for - but the car must already be at passing pace when it happens
r = [drive(s, resume_gap=0.6) for s in SEEDS]
say(
    f'  dives in 0.6 m ahead: fastest beside them before it {max(x["beside"] for x in r):.2f} m/s, contact in {sum(bool(x["hit"]) for x in r)} of 10'
)
if max(x['beside'] for x in r) > PASS_LIMIT:
    bad.append(('fast next to a waiting person', round(max(x['beside'] for x in r), 2)))
assert not bad, bad
print('waiting person checks passed')
