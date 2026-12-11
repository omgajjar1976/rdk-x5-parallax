"""At the line the camera has the last word, and the junction's timetable may confirm or veto it: green on both starts the car even if it did
not watch the light change; the timetable alone never does.   python3 tests/test_told.py"""

import os
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from junction import Crossing, Stage  # noqa: E402
from junction_vision import GREEN, RED  # noqa: E402


def standing():
    """A car standing at its line with the way through placed."""
    c = Crossing()
    c.approach.see(10.0, 0.0, 0.0)
    c.approach.see(10.0, 0.0, 0.2)
    c.move_by(5.6, 0.0, 0.0)
    c.see_map_path([(0.0, 0.0), (10.0, 0.0), (30.0, 0.0)], 2.69)
    assert c.state == Stage.WAITING, c.state
    return c


# (camera, timetable) -> does it set off?   a car that never saw red: it stopped on a green
CASES = [
    ('green, no timetable', [(GREEN, None)] * 5, False),
    ('green and timed green with 8 s left', [(GREEN, (True, 8.0))], True),
    ('green but only 2 s left', [(GREEN, (True, 2.0))] * 5, False),
    ('green but timed red', [(GREEN, (False, 20.0))] * 5, False),
    ('timed green, camera unsure', [(0, (True, 10.0))] * 5, False),
    ('timed green, camera red', [(RED, (True, 10.0))] * 5, False),
    ('watched red turn green, no timetable', [(RED, None)] * 5 + [(GREEN, None)], True),
    ('watched red turn green, timed red', [(RED, None)] * 5 + [(GREEN, (False, 20.0))], False),
]
python = []
for name, seen, goes in CASES:
    c = standing()
    for i, (camera, told) in enumerate(seen):
        c.see_signal(camera, 0, 1.0 + 0.1 * i, None if told is None else ('green' if told[0] else 'red', told[1]))
    python.append(c.state == Stage.CROSSING)
    assert python[-1] == goes, (name, c.state)

lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(ROOT, 'tests', 'cpp', 'told_check.cpp')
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
        for (name, seen, goes), want in zip(CASES, python):
            text = ''.join(
                f'{camera} {-1 if told is None else int(told[0])} {0 if told is None else told[1]}\n'
                for camera, told in seen
            )
            out = subprocess.run(
                [os.path.join(tmp, 'check')], input=text, capture_output=True, text=True, check=True
            ).stdout.strip()
            assert out == str(int(want)), (name, out, want)
    print('C++ decides the same')
print('told checks passed')
