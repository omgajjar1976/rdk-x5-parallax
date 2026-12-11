"""Through the car's own interface: a new destination and a traffic report change the route while driving, the map position follows the car,
and a red that is about to turn eases the speed to arrive on the green.   python3 tests/test_drive_replan.py"""

import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from driver import Driver, Settings  # noqa: E402

MAP = os.path.join(ROOT, 'config', 'maps', 'town_map.json')


def car(route_to='J21_END_J21_E,20.0'):
    d = Driver(
        Settings(
            cruise_mps=20 / 3.6,
            cam_height_m=0.0,
            steer=False,
            stop_line=True,
            use_lidar=False,
            use_odom=False,
            net_check_m=0.0,
            map_file=MAP,
            route_from='END_J01_W_J01_0,12.0',
            route_to=route_to,
        )
    )
    d.camera(284.1, 284.1, 320.0, 176.0, 352)
    return d


def drive(d, seconds, speed=5.0, t=0.0):
    """-> (command, status, time) after driving for `seconds` with nothing in the way."""
    out = None
    for _ in range(int(round(seconds / 0.1))):
        t += 0.1
        d.speedometer(speed, t)
        d.detections((int(t), int(t % 1 * 1e9)), t, [], t)
        out = d.step(t)
    return out[0], out[1], t


d = car()
_, status, t = drive(d, 1.0)
assert status['map']['road'] == 'END_J01_W_J01' and status['map']['route'][-1] == 'J21_END_J21_E', status['map']
x0 = status['map']['at'][0]
_, status, t = drive(d, 0.5, t=t)
assert 2.0 < status['map']['at'][0] - x0 < 3.0, (x0, status['map'])  # the position moves with the car
d.destination('J11_J12,30.0', t)
_, status, t = drive(d, 0.2, t=t)
assert status['map']['goal'] == ['J11_J12', 30.0] and status['map']['route'][-1] == 'J11_J12', status['map']
assert status['map']['note'] == 'new route (destination)'
d.destination('nowhere,3', t)  # ignored
d.destination('rubbish', t)
assert d.goal == ('J11_J12', 30.0)

d = car()
_, status, t = drive(d, 0.5)
d.traffic(json.dumps({'J11_J21': 0.3}), t)
_, status, t = drive(d, 0.2, t=t)
assert status['map']['note'] == 'new route (traffic)' and 'J11_J21' not in status['map']['route'], status['map']
d.traffic('not json', t)
assert d.speeds == {'J11_J21': 0.3}
quiet = car()
quiet.traffic('{}', 0.0)  # nothing blocked: nothing to plan again
assert quiet.replan_for is None

# a red with 5 s left and the line about 25 m off: ease down to arrive after it turns; a green, or a red with ages to go: no change
plan = {
    'cycle': 56,
    'amber': 3,
    'green': {f'{j}|{r}|s': [[6, 22]] for j, r in (('J01', 'END_J01_W_J01'), ('J11', 'J01_J11'), ('J21', 'J11_J21'))},
}
d = car()
d.signal_plan(json.dumps(plan), 0.0)
command, status, t = drive(d, 0.5, speed=5.0)
assert status['signal'][0] == 'red' and command.reason == 'timing', (command, status['signal'])
assert 2.5 <= command.speed < 20 / 3.6, command
plan['green'] = {k: [[0, 40]] for k in plan['green']}
d = car()
d.signal_plan(json.dumps(plan), 0.0)
command, _, _ = drive(d, 0.5)
assert command.reason != 'timing', command
# too close to the junction: the change waits (it is applied once the car is past it)
d = car()
_, status, t = drive(d, 2.0)
d.destination('J11_J12,30.0', t)
_, status, t = drive(d, 0.2, t=t)
assert status['map']['note'] is None and d.replan_for == 'destination', status['map']

# the C++ driver does the same
lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(ROOT, 'tests', 'cpp', 'drive_replan_check.cpp')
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
        out = [
            json.loads(x)
            for x in subprocess.run(
                [os.path.join(tmp, 'check'), MAP], capture_output=True, text=True, check=True
            ).stdout.splitlines()
        ]
    assert out[0]['note'] == 'new route (destination)' and out[0]['route'][-1] == 'J11_J12', out[0]
    assert out[1]['note'] == 'new route (traffic)' and 'J11_J21' not in out[1]['route'], out[1]
    print('C++ driver replans the same')
print('drive replan checks passed')
