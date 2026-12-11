"""LiDAR: the road is not an object, a low box in the lane is, things beside the lane are not; braking rules."""

import math
import os
import subprocess
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from lidar_geom import FRONT_M, Guard, nearest, points_from_ranges  # noqa: E402


def box(x, y, top, n=30):
    rng = np.random.default_rng(1)
    return np.c_[rng.uniform(x, x + 0.1, n), rng.uniform(y - 0.4, y + 0.4, n), rng.uniform(0.15, top, n)]


road = np.c_[
    np.linspace(5, 30, 200),
    np.random.default_rng(2).uniform(-2, 2, 200),
    np.random.default_rng(3).uniform(-0.03, 0.05, 200),
]
assert nearest(road) is None
got = nearest(np.vstack([road, box(18.0, 0.2, 0.4)]))
assert got and abs(got[0] - (18.0 - FRONT_M)) < 0.1 and abs(got[1] - 0.2) < 0.3 and got[2] <= 0.4, got  # a 40 cm box
assert nearest(np.vstack([road, box(18.0, 3.5, 0.8)])) is None  # beside the lane
assert nearest(np.vstack([road, box(18.0, 0.0, 0.8, n=2)])) is None  # two returns: noise
fit = (0.0, 0.0, 0.01, 2.69)  # lane bending left
assert nearest(box(20.0, 4.0, 0.8), fit) and nearest(box(20.0, 0.0, 0.8), fit) is None
# a right turn of 7 m radius: the LiDAR looks along the path itself, not along a parabola fitted to it
turn = [(x, 0.0) for x in np.arange(0.0, 5.01, 0.5)]
turn += [(5.0 + 7.0 * math.sin(a), -7.0 * (1 - math.cos(a))) for a in np.linspace(0.1, math.pi / 2, 16)]
turn += [(12.0, -7.0 - d) for d in np.arange(0.5, 25.0, 0.5)]
assert nearest(box(5.0, -3.3, 1.2), path=turn) is None  # a post on the corner, beside the path
assert nearest(box(16.0, 0.0, 1.2), path=turn) is None  # straight ahead, where the car is not going
around = box(12.0, -12.0, 0.8)  # in the road turned into: 5 m + a quarter circle (11 m) + 5 m along the path
got = nearest(around, path=turn)
assert got and abs(got[0] - (5.0 + 7.0 * math.pi / 2 + 5.0 - FRONT_M)) < 0.5, got
straight = [(x, 0.0) for x in np.arange(0.0, 40.0, 0.5)]
got = nearest(np.vstack([road, box(18.0, 0.2, 0.4)]), path=straight)
assert got and abs(got[0] - (18.0 - FRONT_M)) < 0.1, got
r = np.full((2, 3), np.inf)
r[1, 1] = 10.0  # lower layer, straight ahead
p = points_from_ranges(r, math.pi, 0.35)
assert len(p) == 1 and abs(p[0, 0] - (3.95 + 10 * math.cos(0.175))) < 1e-4 and abs(p[0, 1]) < 1e-4 and p[0, 2] < 0
p = points_from_ranges(np.array([[5.0, np.inf, np.inf]]), math.pi, 0.0)
assert p[0, 1] > 4.9  # first column is on the LEFT

g = Guard()
assert g.speed_cap(0.0, 5.0)[0] == math.inf  # never heard a LiDAR: no limit
v, x = 5.5, 25.0
for i in range(12):  # driving at a standing box
    g.see((x - 0.55 * i, 0, 0.8, 9), 0.1 * i, v)
cap, why = g.speed_cap(1.1, v)
assert why == 'lidar slow' and abs(g.object_speed) < 0.2 and 0 < cap < 20, (cap, why)
g.see((6.0, 0, 0.8, 9), 1.2, v)
assert g.speed_cap(1.2, v) == (0.0, 'lidar brake')
assert g.speed_cap(2.0, v) == (0.0, 'no lidar')
g = Guard()
for i in range(12):  # a car ahead at our speed: left to following
    g.see((15.0, 0, 1.5, 40), 0.1 * i, v)
assert abs(g.object_speed - v) < 0.2 and g.speed_cap(1.1, v) == (math.inf, None)
g.see(None, 1.2, v)
assert g.speed_cap(1.2, v)[0] == math.inf
# the C++ code gives the same answers on the turn
root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
lib = os.path.join(root, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(root, 'tests', 'cpp', 'lidar_path_check.cpp')
        build = subprocess.run(
            [
                'g++',
                '-std=c++17',
                '-O1',
                '-I',
                os.path.join(root, 'cpp', 'include'),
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
        for cloud in (box(5.0, -3.3, 1.2), box(16.0, 0.0, 1.2), around):
            text = (
                f'{len(turn)}\n'
                + ''.join(f'{x} {y}\n' for x, y in turn)
                + ''.join(f'{x} {y} {z}\n' for x, y, z in cloud)
            )
            out = subprocess.run(
                [os.path.join(tmp, 'check')], input=text, capture_output=True, text=True, check=True
            ).stdout.split()
            want = nearest(cloud, path=turn)
            assert (out[0] == 'none') == (want is None), (out, want)
            if want:
                assert abs(float(out[0]) - want[0]) < 0.01 and abs(float(out[1]) - want[1]) < 0.01, (out, want)
        print('C++ gives the same answers on a turn')
print('lidar checks passed')
