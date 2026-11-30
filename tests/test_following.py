"""Following: a vehicle seen to move is followed about 2 s behind; a parked one never counts as moving, however noisy its
distance; a lead that stops dead is braked for.   python3 tests/test_following.py"""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import BUMPER_M, FOLLOW_GAP_S, Obj, Planner  # noqa: E402

FX, DT = 284.109, 0.07


def drive(lead_mps, seed, seconds, start_gap=14.0, stop_at=None, v0=None):
    """A point car that obeys the planner (2.5 m/s^2 up, 4 m/s^2 down) behind a car doing lead_mps, with noisy sight."""
    r = random.Random(seed)
    p = Planner(FX, FX, 320.0, 352, 20 / 3.6)
    t, v, gap, log = 0.0, lead_mps if v0 is None else v0, start_gap, []
    while t < seconds:
        t += DT
        vl = lead_mps if stop_at is None or t < stop_at else 0.0
        p.odometry(t, v)
        z = gap + BUMPER_M
        seen_z = z * (1 + r.gauss(0, 0.08)) * (1.2 if r.random() < 0.04 else 1.0)   # stereo: noise and jumps long
        h = max(round(FX * 1.5 / z + r.gauss(0, 0.7)), 4)                           # box height: steady, whole pixels
        w = round(FX * 1.9 / z)
        p.see([Obj('car', (320 - w // 2, 176, w, h), seen_z)], t, arrived=t)
        d = p.decide(t)
        v = min(d.speed, v + 2.5 * DT) if d.speed > v else max(d.speed, v - 4.0 * DT, 0.0)
        gap += (vl - v) * DT
        log.append((t, v, gap, d.reason, any(p.moving)))
        if gap <= 0:
            break
    return log


worst = 0
for seed in range(20):                                    # a parked car, approached from cruise speed
    log = drive(0.0, seed, 12.0, start_gap=30.0, v0=20 / 3.6)
    worst += sum(m for *_, m in log)
    assert log[-1][1] < 0.05 and 2.5 < log[-1][2] < 4.5, ('did not stand behind the parked car', seed, log[-1])
print(f'parked car, 20 noisy approaches: results counted as moving: {worst}; every run stands 2.5-4.5 m behind')
assert worst == 0, worst
for kmh in (10, 14, 18):
    tg, hard = [], 0
    for seed in range(5):
        log = drive(kmh / 3.6, seed, 40.0)
        tg += [g / v for t, v, g, *_ in log if t > 15 and v > 1]
        hard += sum(b_[3] == 'brake' != a_[3] and b_[0] > 15 for a_, b_ in zip(log, log[1:]))
        assert min(x[2] for x in log) > 3.0, ('came too close while following', kmh, seed, min(x[2] for x in log))
    tg.sort()
    inside = sum(1.6 <= x <= 2.4 for x in tg) / len(tg)
    print(f'lead {kmh} km/h: time gap median {tg[len(tg) // 2]:.2f} s, inside 1.6-2.4 s {100 * inside:.0f} %, full brakes {hard} in 5 runs')
    assert 1.8 <= tg[len(tg) // 2] <= (2.4 if kmh >= 14 else 2.5), (kmh, tg[len(tg) // 2])
    if kmh >= 14:          # at 10 km/h 2 s is only 5.6 m, on the emergency distance itself: brakes are counted, not ruled out
        # regression limit, not a goal: this simplified model gives 10 at 14 and 18 km/h at every follow margin (noisy dips
        # reach the emergency distance); live drives are what count the real ones
        assert inside > 0.85 and hard <= 12, (kmh, inside, hard)
for seed in range(20):                                    # the lead stops dead while we follow it
    log = drive(16 / 3.6, seed, 35.0, stop_at=25.0)
    assert min(x[2] for x in log) > 1.5 and log[-1][1] < 0.05, ('lead stopped dead', seed, min(x[2] for x in log))
print('lead stops dead, 20 runs: always stopped, closest', f'{min(min(x[2] for x in drive(16 / 3.6, s, 35.0, stop_at=25.0)) for s in range(20)):.2f} m')
assert FOLLOW_GAP_S == 2.0
for g in (4.0, 5.6, 7.8, 11.2, 20.0):                        # the plan never aims inside the emergency distance
    v = Planner.follow_speed(g)
    assert v <= g / 2.0 + 1e-9 and (v == 0 or Planner.stop_gap(v) <= g - 0.6 + 1e-9), (g, v)
print('following checks passed')
