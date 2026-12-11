"""The signal timetable the car is sent, and routes that count the wait at each signal. Parallax Town, whose junctions all run one 56 s cycle:
east-west straight, north-south straight, east-west left arrow, north-south left arrow.   python3 tests/test_signal_timing.py"""

import itertools
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
sys.path.insert(0, os.path.join(ROOT, 'sim'))
sys.path.insert(0, os.path.join(ROOT, 'sim', 'controllers', 'hil_signals'))
from route_map import RouteMap  # noqa: E402
from signal_plan import state as true_state  # noqa: E402
from signal_timing import MIN_CROSS_S, SignalTiming  # noqa: E402
from timetable import town_timetable  # noqa: E402

MAP = os.path.join(ROOT, 'config', 'maps', 'town_map.json')
town = RouteMap.load(MAP)
plan = town_timetable()
timing = SignalTiming(plan)
assert plan['cycle'] == 56 and plan['amber'] == 3

# what it says is what the lamps show, for every tenth of a cycle, straight and left, an east-west and a north-south approach
for road, group in (('J01_J11', 'A'), ('J10_J11', 'B')):
    for direction, kind in (('s', 'straight'), ('r', 'straight'), ('l', 'left')):
        for k in range(1120):
            t = k * 0.1 + 0.05
            assert timing.state('J11', road, direction, t)[0] == true_state(t, group, kind), (road, direction, t)
assert timing.state('J11', 'J01_J11', 's', 2.0) == ('green', 10.0)
assert timing.state('J11', 'J01_J11', 's', 13.0) == ('amber', 2.0)
colour, left = timing.state('J11', 'J01_J11', 's', 20.0)
assert colour == 'red' and abs(left - 36.0) < 1e-9, (colour, left)
assert timing.state('J11', 'nowhere', 's', 0.0) is None

# the wait for a car arriving then: none on a green with time to get through, else until the next green
assert timing.wait('J11', 'J01_J11', 's', 2.0) == 0.0
assert abs(timing.wait('J11', 'J01_J11', 's', 12.0 - MIN_CROSS_S + 0.5) - (56.0 - (12.0 - MIN_CROSS_S + 0.5))) < 1e-9
assert abs(timing.wait('J11', 'J01_J11', 's', 20.0) - 36.0) < 1e-9
assert abs(timing.wait('J11', 'J01_J11', 'l', 20.0) - 14.0) < 1e-9
# averaged over arrivals at random moments
assert abs(timing.expected_wait('J11', 'J01_J11', 's') - (56 - 12) ** 2 / (2 * 56)) < 1e-9
assert timing.expected_wait('J11', 'J01_J11', 'l') > timing.expected_wait('J11', 'J01_J11', 's')

# routes: without timing exactly as before; with it never slower, and for some trips and departure times a different and quicker way
trips = []
for start, goal in itertools.product(
    ('END_J01_W_J01_0', 'END_J10_S_J10_0', 'J01_J11_0', 'END_J00_W_J00_0'),
    ('J21_J22', 'J12_J22', 'J11_J12', 'J22_J12', 'J10_J20'),
):
    plain = town.route(start, 5.0, goal, 30.0)
    if plain is None:
        continue
    again = town.route(start, 5.0, goal, 30.0, timing=None)
    assert [x.id for x in plain.lanes] == [x.id for x in again.lanes] and plain.cost_s == again.cost_s
    for t0 in (0.0, 10.0, 20.0, 30.0, 40.0, 50.0):
        aware = town.route(start, 5.0, goal, 30.0, timing=timing, t0=t0)
        was, now = town.drive_time(plain, 5.0, 30.0, timing, t0), town.drive_time(aware, 5.0, 30.0, timing, t0)
        assert abs(now - aware.cost_s) < 1e-6, (start, goal, t0, now, aware.cost_s)
        assert now <= was + 1e-6, (start, goal, t0, now, was)
        if was - now > 5.0:
            trips.append((was - now, start, goal, t0, plain.roads(), aware.roads()))
assert trips, 'waiting at signals never changed a route'
gain, start, goal, t0, before, after = max(trips)
print(
    f'{len(trips)} trip times where the signals change the route; most: {start} -> {goal} at t={t0:.0f}: {gain:.0f} s quicker'
)
print('   shortest drive ', before)
print('   with signals   ', after)

# slow traffic on a road pushes the route off it
plain = town.route('END_J01_W_J01_0', 5.0, 'J21_END_J21_E', 20.0)
jam = {'J11_J21': 0.5}
around = town.route('END_J01_W_J01_0', 5.0, 'J21_END_J21_E', 20.0, speeds=jam)
assert 'J11_J21' in plain.roads() and 'J11_J21' not in around.roads(), (plain.roads(), around.roads())

# the C++ search finds the same routes
lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(ROOT, 'tests', 'cpp', 'timing_check.cpp')
        build = subprocess.run(
            [
                'g++',
                '-std=c++17',
                '-O1',
                '-I',
                os.path.join(ROOT, 'cpp', 'include'),
                check,
                lib,
                '-o',
                os.path.join(tmp, 'check'),
                *flags,
            ],
            capture_output=True,
            text=True,
        )
        assert build.returncode == 0, build.stderr[-2000:]
        with open(os.path.join(tmp, 'plan.json'), 'w') as f:
            json.dump(plan, f)
        queries, wants = [], []
        for _, start, goal, t0, _, _ in trips[:20]:
            r = town.route(start, 5.0, goal, 30.0, timing=timing, t0=t0, speeds={'J10_J11': 4.0})
            queries.append(f'{start} 5.0 {goal} 30.0 {t0}')
            wants.append((r.cost_s, ','.join(x.id for x in r.lanes), timing.state('J11', 'J10_J11', 'l', t0)))
        out = subprocess.run(
            [os.path.join(tmp, 'check'), MAP, os.path.join(tmp, 'plan.json')],
            input='\n'.join(queries) + '\n',
            capture_output=True,
            text=True,
            check=True,
        ).stdout.splitlines()
    for line, (cost, lanes, (colour, left)) in zip(out, wants):
        got = line.split()
        assert (
            abs(float(got[0]) - cost) < 1e-6
            and got[1] == lanes
            and got[2] == colour
            and abs(float(got[3]) - left) < 1e-6
        ), (line, cost, lanes, colour, left)
    assert len(out) == len(wants)
    print('C++ finds the same routes')
print('signal timing checks passed')
