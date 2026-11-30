"""A car overtaking in the next lane must never brake us (seen live: gap read 0.0 m with 20-29 m of free road).
   python3 tests/test_overtake.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import Obj, Planner  # noqa: E402

CRUISE = 20 / 3.6
for side in (1, -1):
    for x_m, rate in ((3.6, 5.0), (4.2, 8.0), (5.4, 6.0)):        # metres beside our centre line, m/s faster than us
        p = Planner(284.1, 284.1, 320.0, 352, CRUISE)
        bad = []
        for i in range(30):
            t, z = 1.0 + 0.1 * i, 2.4 + rate * 0.1 * i
            p.odometry(t, CRUISE)
            lo, hi = sorted((320 + side * (x_m - 0.9) * 284.1 / z, 320 + side * (x_m + 0.9) * 284.1 / z))
            lo, hi = max(lo, 0.0), min(hi, 639.0)                  # clipped by the image like a real detection
            if hi - lo >= 8:
                h = min(1.5 * 284.1 / z, 170.0)
                p.see([Obj('car', (lo, max(180 - h * 0.4, 0), hi - lo, h), z)], t)
            else:
                p.see([], t)
            d = p.decide(t)
            if d.reason != 'cruise':
                bad.append((round(z, 1), d.reason, round(d.gap, 1), p.nearest and p.nearest[3]))
        assert not bad, (f'overtaking car {side * x_m:+.1f} m beside, {rate} m/s faster', bad[:3])
print('overtake checks passed')
