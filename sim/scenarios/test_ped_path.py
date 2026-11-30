"""python3 scenarios/test_ped_path.py"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'controllers', 'pedestrian'))
from ped_path import walk_clock

assert walk_clock(2.0, 1.0) == 2.0                                   # no pause: plain time
assert walk_clock(1.0, 1.0, 3.0, 4.0) == 1.0                         # before the pause
assert walk_clock(3.0, 1.0, 3.0, 4.0) == 3.0 and walk_clock(6.9, 1.0, 3.0, 4.0) == 3.0      # standing for 4 s
assert abs(walk_clock(8.0, 1.0, 3.0, 4.0) - 4.0) < 1e-9              # walks on afterwards
assert walk_clock(3.0, 2.0, 4.0, 1.0) == 2.0                         # distance, not time, sets where it stops
ts = [walk_clock(i * 0.1, 1.3, 2.5, 2.0) for i in range(100)]
assert all(b >= a - 1e-9 and b - a <= 0.1 + 1e-9 for a, b in zip(ts, ts[1:])), 'never jumps, never goes back'
print('pedestrian path checks passed')
