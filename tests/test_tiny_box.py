"""A distance that makes a road user a few centimetres big is a stereo mismatch, not an obstacle. Town, 7 Dec: a distant "truck" box
28 x 9 px read at 0.17 m braked the car hard on an empty road; the locked wheels then cost the odometry 3 m.   python3 tests/test_tiny_box.py"""

import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from planner_logic import Obj, Planner  # noqa: E402


def drive(cls, box, z):
    """The planner's decision at 5 m/s after three results that show this one object."""
    p = Planner(284.109, 284.109, 320.0, 352, 20 / 3.6, cy=176.0)
    out = None
    for i in range(8):
        t = i * 0.1
        p.odometry(t, 5.0)
        p.see([Obj(cls, box, z)], t, t)
        out = p.decide(t)
    return out


# the logged phantoms: (class, box x y w h, stereo distance)
for cls, box, z in (
    ('truck', (306, 176, 28, 9), 0.17),
    ('truck', (302, 176, 37, 12), 0.42),
    ('car', (315, 176, 10, 8), 0.85),
    ('car', (314, 176, 12, 7), 1.32),
):
    got = drive(cls, box, z)
    assert not got.reason.startswith('brake'), (cls, box, z, got)
# something hanging in the air is not on the road: the overhead signal read as a "bus" 12 m ahead (7 Dec) stopped the car on green
for z in (9.0, float('nan')):
    got = drive('bus', (337 - 16, 101, 32, 15), z)
    assert not got.reason.startswith('brake'), ('overhead', z, got)
# a car up a slope (its foot a little above the horizon) still counts
assert drive('car', (290, 118, 60, 45), 8.0).reason.startswith('brake')
# real ones still brake: a car 5 m ahead, a person 5 m ahead with only the head and shoulders showing
assert drive('car', (270, 150, 100, 80), 5.0).reason.startswith('brake')
assert drive('person', (308, 150, 24, 22), 5.0).reason.startswith('brake')

# the C++ code decides the same (and ignores the far blob beside our signal head: the last two lines)
root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
lib = os.path.join(root, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(root, 'tests', 'cpp', 'phantom_check.cpp')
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
        out = subprocess.run([os.path.join(tmp, 'check')], capture_output=True, text=True, check=True).stdout.split(
            '\n'
        )
    assert not any(r.startswith('brake') for r in out[:4]), out
    assert out[4].startswith('brake') and out[5].startswith('brake'), out
    assert not out[6].startswith('brake') and out[7].startswith('brake'), out
    assert out[8:10] == ['3', '0'], out
    print('C++ gives the same answers')
print('tiny box checks passed')
