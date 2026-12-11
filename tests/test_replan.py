"""Replanning while driving: where the car is on the map from its route and odometer, and a new route from there - for a new destination or
slow traffic - that the car can actually take (no lane change, no u-turn, not on top of a junction).   python3 tests/test_replan.py"""

import os
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from guidance import Guide  # noqa: E402
from replan import LATER, NO_ROUTE, position, replan  # noqa: E402
from route_map import RouteMap  # noqa: E402

MAP = os.path.join(ROOT, 'config', 'maps', 'town_map.json')
town = RouteMap.load(MAP)


def guide_for(start, offset, road, goal):
    return Guide(town.route(start, offset, road, goal), offset, goal)


# where the car is: on the first lane by the odometer, later from the line of the junction behind
g = guide_for('END_J01_W_J01_0', 12.0, 'J21_END_J21_E', 20.0)
lane, offset = position(g, 7.0, None)
assert lane.id == 'END_J01_W_J01_0' and abs(offset - 19.0) < 1e-9, (lane.id, offset)
g.advance()
assert position(g, 70.0, None) is None  # no line behind to measure from
line = 28.0  # J01's line on the odometer
lane, offset = position(g, line + Guide.transit_m(g.previous()) + 11.0, line)
assert lane.road == 'J01_J11' and abs(offset - 11.0) < 1e-9, (lane.id, offset)
assert position(g, line + 2.0, line) == (g.previous().to_lane, 0.0)  # still in the junction: at the new lane's start

# a new destination: the route from here, measured on the same odometer
odo = line + Guide.transit_m(g.previous()) + 5.0
new = replan(town, g, odo, line, ('J12_J22', 30.0))
assert isinstance(new, Guide) and new.goal == ('J12_J22', 30.0), new
assert new.route.lanes[0].road == 'J01_J11' and new.route.lanes[-1].road == 'J12_J22', new.route.roads()
assert all(x is not None and x.dir != 't' for x in new.route.links)
here = position(new, odo, line)
assert here[0].road == 'J01_J11' and abs(here[1] - 5.0) < 1e-6, here
assert abs(new.expected_line(odo, line) - g.expected_line(odo, line)) < 0.6, (
    new.expected_line(odo, line),
    g.expected_line(odo, line),
)

# too close to the next junction to change what is done there: later
near = line + Guide.transit_m(g.previous()) + g.current().lane.length - g.current().lane.stop_back_m - 8.0
assert replan(town, g, near, line, ('J12_J22', 30.0)) == LATER

# slow traffic ahead moves the route off the road; the same destination without a good enough gain keeps the old one
assert 'J11_J21' in g.route.roads()
moved = replan(town, g, odo, line, g.goal, speeds={'J11_J21': 0.3})
assert isinstance(moved, Guide) and 'J11_J21' not in moved.route.roads(), moved
assert replan(town, g, odo, line, g.goal) is None  # nothing changed: keep
assert replan(town, g, odo, line, g.goal, speeds={'J00_J10': 0.3}) is None  # a jam elsewhere
assert replan(town, g, odo, line, ('nowhere', 1.0)) == NO_ROUTE

# a destination just behind on this road is reached the long way round, without a u-turn
back = replan(town, g, odo, line, ('J01_J11', 2.0))
assert isinstance(back, Guide) and all(x.dir != 't' for x in back.route.links) and len(back.steps) >= 3, (
    back and back.route.roads()
)

# the C++ code gives the same answers
lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    cases = [
        (odo, ('J12_J22', 30.0), {}),
        (near, ('J12_J22', 30.0), {}),
        (odo, g.goal, {'J11_J21': 0.3}),
        (odo, g.goal, {}),
        (odo, ('nowhere', 1.0), {}),
        (odo, ('J01_J11', 2.0), {}),
    ]
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(ROOT, 'tests', 'cpp', 'replan_check.cpp')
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
        for at, goal, speeds in cases:
            args = [
                os.path.join(tmp, 'check'),
                MAP,
                str(at),
                str(line),
                goal[0],
                str(goal[1]),
                ','.join(f'{k}={v}' for k, v in speeds.items()) or '-',
            ]
            text = subprocess.run(args, capture_output=True, text=True, check=True).stdout.strip()
            out = text.split() if text.startswith('new') else [text]
            want = replan(town, g, at, line, goal, speeds=speeds)
            if isinstance(want, Guide):
                assert out[0] == 'new' and out[1] == ','.join(x.id for x in want.route.lanes), (out, want.route.roads())
                assert abs(float(out[2]) - want.expected_line(at, line)) < 1e-6, (out, want.expected_line(at, line))
            else:
                assert out[0] == (want or 'keep'), (out, want)
    print('C++ replans the same')
print('replan checks passed')
