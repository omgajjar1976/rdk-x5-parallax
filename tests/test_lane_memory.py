"""The lane carried on by odometry, and the double verification of the camera's lane with it (lane_memory.py, driver.py).
python3 tests/test_lane_memory.py"""

import os
import sys


ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from driver import Driver, Settings  # noqa: E402
from lane_memory import DISTRUST_M, HOLD_M, HOLD_S, LaneMemory  # noqa: E402

# ---- the memory alone: a lane seen 0.3 m to the left, pointing 0.02 rad left
m = LaneMemory()
assert m.predict((0.0, 0.0, 0.0), 0.0) is None  # nothing seen yet
m.anchor_at((0.3, 0.02, 0.0, 2.69), (0.0, 0.0, 0.0), 0.0)
c0, c1, c2, half = m.predict((10.0, 0.0, 0.0), 1.0)
assert (
    abs(c0 - 0.5) < 1e-6 and abs(c1 - 0.02) < 1e-6 and abs(c2) < 1e-6 and half == 2.69
)  # 10 m on: the lane has drifted 0.2 m left of the car
c0, c1, _, _ = m.predict(
    (20.0, 1.0, 0.1), 2.0
)  # the car moved to y = 1.0 and turned 0.1 rad left: the lane is 0.3 m right and 0.08 rad right of it
assert abs(c0 + 0.3) < 0.01 and abs(c1 + 0.08) < 0.01, (c0, c1)  # (slopes, not angles: tan 0.1 = 0.1003)
assert (
    m.predict((HOLD_M + 5.0, 0.0, 0.0), 1.0) is None and m.predict((5.0, 0.0, 0.0), HOLD_S + 1.0) is None
)  # too far, too long
assert abs(LaneMemory.differs((0.0, 0.0, 0.0, 2.69), (0.0, 0.1, 0.0, 2.69)) + 1.0) < 1e-9

# ---- the driver: camera, odometry, and the lane in use
SETTINGS = Settings(20 / 3.6, 0.0, True, False, True, True, 0.0, 'none', 'none', 'none', 'none')
d = Driver(SETTINGS)


def lane_message(t, fit):
    d.speed_t = t
    d.lane_seen({'stamp': t, 'fit': fit, 'stop': None, 'arm': None}, t)


def at(t, x):
    d.odometry(x, 0.0, 0.0, 5.0, t)


good = (0.0, 0.0, 0.0, 2.69)
for k in range(10):  # driving straight in the lane, the camera sees it
    at(0.1 * k, 0.5 * k)
    lane_message(0.1 * k, good)
fit, source = d.lane_in_use(1.0)
assert source == 'camera' and fit == good, (fit, source)
# the camera loses the lane (a queue hides the paint): the remembered lane steers, for a while, slowly
at(2.0, 10.0)
fit, source = d.lane_in_use(2.0)
assert source == 'map hold' and abs(fit[0]) < 1e-6, (fit, source)
d.odom_t = 2.0
d.planner = None
assert d.lane_in_use(2.4)[1] == 'map hold'
# the memory runs out: no lane (the car stops: it cannot steer)
at(HOLD_S + 2.0, 10.0 + HOLD_M + 5.0)
assert d.lane_in_use(HOLD_S + 2.0) == (None, None)
# the camera's lane is far from what the memory says (the next lane's lines): not believed
d = Driver(SETTINGS)
for k in range(10):
    at(0.1 * k, 0.5 * k)
    lane_message(0.1 * k, good)
wrong = (3.5, 0.0, 0.0, 2.69)  # plausible as a lane (within 4 m) but 3.5 m from the one the memory carries
assert DISTRUST_M < 3.5
for k in range(10, 14):
    at(0.1 * k, 0.5 * k)
    lane_message(0.1 * k, wrong)
fit, source = d.lane_in_use(1.4, 1.4)
assert source == 'map hold' and abs(fit[0]) < 1e-6, (fit, source)  # still the lane we were in
# a camera lane near the memory's only refreshes it
d = Driver(SETTINGS)
for k in range(10):
    at(0.1 * k, 0.5 * k)
    lane_message(0.1 * k, good)
at(1.0, 5.0)
lane_message(1.0, (0.4, 0.0, 0.0, 2.69))
fit, source = d.lane_in_use(1.0, 1.0)
assert source == 'camera' and d.differing == 0

# a fit that cannot be a lane (pointing 37 degrees off, from the search right after a junction) is not the camera's lane: the memory steers on
d = Driver(SETTINGS)
for k in range(10):
    at(0.1 * k, 0.5 * k)
    lane_message(0.1 * k, good)
for k in range(10, 13):
    at(0.1 * k, 0.5 * k)
    lane_message(0.1 * k, (-2.31, -0.64, -0.01, 2.75))
assert d.lane[0] == good  # the nonsense was not taken as the camera's lane
at(2.4, 12.0)  # on, the last good camera lane now old: the memory steers
fit, source = d.lane_in_use(2.4)
assert source == 'map hold' and abs(fit[0]) < 1e-6 and abs(fit[1]) < 1e-6, (fit, source)

# the C++ memory remembers the same lanes
import subprocess  # noqa: E402
import tempfile  # noqa: E402

lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if os.path.exists(lib):
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        exe = os.path.join(tmp, 'check')
        build = subprocess.run(
            [
                'g++',
                '-std=c++17',
                '-O1',
                '-I',
                os.path.join(ROOT, 'cpp', 'include'),
                os.path.join(ROOT, 'tests', 'cpp', 'lane_memory_check.cpp'),
                lib,
                '-o',
                exe,
                *flags,
            ],
            capture_output=True,
            text=True,
        )
        assert build.returncode == 0, build.stderr[-2000:]
        out = subprocess.run([exe], capture_output=True, text=True, check=True).stdout.strip().split('\n')
    m2 = LaneMemory()
    cases = [((0, 0, 0), 0.0)]
    expected = [m2.predict((0, 0, 0), 0.0)]
    m2.anchor_at((0.3, 0.02, 0.0, 2.69), (0, 0, 0), 0.0)
    for pose, t in (((10, 0, 0), 1.0), ((20, 1.0, 0.1), 2.0), ((45, 0, 0), 1.0), ((5, 0, 0), 13.0)):
        expected.append(m2.predict(pose, t))
    m2.anchor_at((-0.2, -0.03, 0.002, 2.69), (3, 1, 0.2), 0.0)
    expected.append(m2.predict((18, 2.5, 0.25), 3.0))
    for line, want in zip(out, expected):
        assert (line == 'none') == (want is None), (line, want)
        if want is not None:
            assert max(abs(a - b) for a, b in zip(map(float, line.split()), want)) < 2e-4, (line, want)
    print('lane memory ok (Python = C++)')
else:
    print('lane memory ok (Python; C++ not built)')
