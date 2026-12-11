"""The C++ and Python junction paths agree (the path from the map, and the lane fit the crossing steers by). Needs cpp_build.
python3 tests/test_guidance_cpp.py"""

import os
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('skipped: C++ not built (tools/build_cpp.sh)')
    raise SystemExit(0)
from guidance import Guide  # noqa: E402
from junction import Crossing  # noqa: E402
from route_map import RouteMap  # noqa: E402

map_path = os.path.join(ROOT, 'config', 'maps', 'sf_map.json')
with tempfile.TemporaryDirectory() as tmp:
    exe = os.path.join(tmp, 'check')
    flags = subprocess.run(
        ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
    ).stdout.split()
    build = subprocess.run(
        [
            'g++',
            '-std=c++17',
            '-O1',
            '-I',
            os.path.join(ROOT, 'cpp', 'include'),
            os.path.join(ROOT, 'tests', 'cpp', 'guide_check.cpp'),
            lib,
            '-o',
            exe,
            *flags,
        ],
        capture_output=True,
        text=True,
    )
    if build.returncode != 0:
        print('skipped: cannot build the check here:', build.stderr.splitlines()[:2])
        raise SystemExit(0)
    lines = subprocess.run([exe, map_path], capture_output=True, text=True).stdout.splitlines()

guide = Guide(RouteMap.load(map_path).route('419633751_1', 5.0, '255168047_1', 40.0))
fits = [(0.0, 0.0, 0.0, 1.75), (0.5, 0.0875, 0.0, 1.75), (-0.3, -0.05, 0.004, 1.5)]
for line, fit in zip(lines[:3], fits):
    points, half = Guide.path(guide.current(), 4.4, fit)
    got = line.split()
    assert int(got[1]) == len(points) and abs(float(got[2]) - half) < 1e-9, (got[:3], len(points))
    picks = [points[0], points[len(points) // 4], points[len(points) // 2], points[-1]]
    values = [float(v) for v in got[3:]]
    for (x, y), gx, gy in zip(picks, values[0::2], values[1::2]):
        assert abs(x - gx) < 1e-3 and abs(y - gy) < 1e-3, ((x, y), gx, gy)

points, half = Guide.path(guide.current(), 4.4, fits[1])
c = Crossing()
c.approach.see(10.0, 0.0, 0.0, True)
c.approach.see(10.0, 0.0, 0.2, True)
c.move_by(5.6, 0.0, 0.0)
for i in range(6):
    c.see_signal(1, t=0.1 * i)
c.see_map_path(points, half)
c.see_signal(3, t=2.0)
expected = []
for _ in range(2):
    f = c.virtual_lane()
    expected.append((c.state.value, *f, c.path_steering(5.5)))
    c.move_by(12.0, 0.0, 3.0)
for line, (stage, *f, steer) in zip(lines[3:], expected):
    got = line.split()
    assert got[0] == 'fit' and all(abs(float(a) - b) < 1e-3 for a, b in zip(got[2:6], f)), (line, f)
    assert abs(float(got[7]) - steer) < 1e-4, (line, steer)  # the steering angle on the held path
    assert stage == 'crossing', stage
print('guidance C++ = Python')
