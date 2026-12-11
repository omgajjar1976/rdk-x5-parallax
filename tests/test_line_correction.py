"""A stop line fixed from two poor far-off sightings is put right by the sightings that follow. Town, 7 Dec: the line was held 1.55 m short,
every later (correct) sighting was ignored for disagreeing, and the right turn laid from it cut the corner.   python3 tests/test_line_correction.py"""

import os
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from junction import Approach  # noqa: E402


def line_after(positions):
    """Where the line is held after sightings that put it at these odometer positions, 0.1 s apart."""
    a = Approach()
    for i, at in enumerate(positions):
        a.see(15.0, at - 15.0, i * 0.1)
    return a.line


CASES = {
    'wrong pair, then the real line': [26.45, 26.45] + [28.0] * 12,
    'one stray sighting is ignored': [28.0, 28.0, 26.0, 28.0, 28.0],
    'three strays in a row are ignored': [28.0, 28.0, 26.0, 26.0, 26.0, 28.0],
    'scattered strays never add up': [28.0, 28.0, 26.0, 29.9, 26.0, 29.9, 26.0, 29.9],
    'paint far beyond is another line': [28.0, 28.0] + [40.0] * 8,
}
WANT = {'wrong pair, then the real line': 28.0}  # every other case: stays at 28
for name, seen in CASES.items():
    got = line_after(seen)
    assert abs(got - WANT.get(name, 28.0)) < 0.1, (name, got)

lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(ROOT, 'tests', 'cpp', 'line_correction_check.cpp')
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
        for name, seen in CASES.items():
            out = subprocess.run(
                [os.path.join(tmp, 'check')], input=' '.join(map(str, seen)), capture_output=True, text=True, check=True
            ).stdout
            assert abs(float(out) - line_after(seen)) < 1e-3, (name, out)
        print('C++ holds the same lines')
print('line correction checks passed')
