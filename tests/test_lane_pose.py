"""The lane sampled on the approach is a line on the ROAD: when the car's heading or place changes before the map path is placed (it stopped
crooked behind a car and straightened up), the line must not turn with the car. Town, 7 Dec: the last right turn then ran 4 m wide.
python3 tests/test_lane_pose.py"""

import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from guidance import LanePose  # noqa: E402


def seen_from(pose):
    """The camera's fit (c0, c1, 0, half) of a lane that runs along y = 0 of the odometry frame, from the car at pose (x, y, heading)."""
    x, y, h = pose
    return (-y / math.cos(h), -math.tan(h), 0.0, 2.69)


def samples():
    """The car comes up crooked (heading 0.09), 0.4 m left of the lane, its camera reading that truly: (to_line, fit, pose)."""
    return [(30.0 - k, seen_from((k, 0.4, 0.09)), (k, 0.4, 0.09)) for k in range(0, 14)]


NOW = (20.0, 0.2, -0.01)  # straightened up since
CASES = {'with odometry': True, 'without': False}
got = {}
for name, with_pose in CASES.items():
    p = LanePose()
    for to_line, fit, pose in samples():
        p.see(to_line, fit, pose if with_pose else None)
    got[name] = p.fit(seen_from(NOW), NOW if with_pose else None)
true = seen_from(NOW)
assert abs(got['with odometry'][1] - true[1]) < 0.005 and abs(got['with odometry'][0] - true[0]) < 0.03, (
    got['with odometry'],
    true,
)
assert abs(got['without'][1] + math.tan(0.09)) < 1e-6, got['without']  # as before: the samples as taken

# headings that wrap past pi are the same lane
p = LanePose()
for k in range(6):
    p.see(20.0 - k, (0.0, 0.0, 0.0, 2.69), (-float(k), 0.0, math.pi if k % 2 else -math.pi))
fit = p.fit((0.0, 0.0, 0.0, 2.69), (-8.0, 0.0, -math.pi))
assert abs(fit[1]) < 1e-6 and abs(fit[0]) < 1e-6, fit

lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(ROOT, 'tests', 'cpp', 'lane_pose_check.cpp')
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
        for name, with_pose in CASES.items():
            text = ''.join(f'{t} {f[0]} {f[1]} {p_[0]} {p_[1]} {p_[2]}\n' for t, f, p_ in samples())
            last = seen_from(NOW)
            out = subprocess.run(
                [os.path.join(tmp, 'check'), str(int(with_pose)), str(last[0]), str(last[1]), *map(str, NOW)],
                input=text,
                capture_output=True,
                text=True,
                check=True,
            ).stdout.split()
            assert max(abs(float(a) - b) for a, b in zip(out, got[name])) < 1e-4, (name, out, got[name])
    print('C++ places the same lane')
print('lane pose checks passed')
