"""The C++ and Python signal maps agree (same expected head positions and the same choice of ours). Needs cpp_build; skips without.
python3 tests/test_signal_map_cpp.py"""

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
from junction_vision import GREEN, RED  # noqa: E402
from signal_map import expected, ours, parse  # noqa: E402

with tempfile.TemporaryDirectory() as tmp:
    exe = os.path.join(tmp, 'check')
    cflags = subprocess.run(
        ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
    ).stdout.split()
    build = subprocess.run(
        [
            'g++',
            '-std=c++17',
            '-O1',
            '-I',
            os.path.join(ROOT, 'cpp', 'include'),
            os.path.join(ROOT, 'tests', 'cpp', 'signal_map_check.cpp'),
            lib,
            '-o',
            exe,
            *cflags,
        ],
        capture_output=True,
        text=True,
    )
    if build.returncode != 0:
        print('skipped: cannot build the check here:', build.stderr.splitlines()[:2])
        raise SystemExit(0)
    lines = subprocess.run([exe], capture_output=True, text=True).stdout.strip().splitlines()

heads = parse('1,-3.0,2.4/3,-3.0,2.4/1,-6.0,2.4,0')
fits = [(0.0, 0.0, 0.0, 1.75), (0.5, 0.0875, 0.0, 1.75), (-0.3, -0.05, 0.004, 1.5)]
rows = [e for fit in fits for e in expected(heads, 4.5, fit, 284.1, 284.1, 320.0, 176.0)]
assert len(lines) == len(rows) + 1, (len(lines), len(rows))
for line, row in zip(lines, rows):
    got = [float(v) for v in line.split()]
    assert all(abs(g - r) < 1e-3 for g, r in zip(got[:4], row[:4])) and int(got[4]) == int(row[4]), (got, row)
want = expected(heads, 4.5, fits[0], 284.1, 284.1, 320.0, 176.0)
a = (int(want[0][0] - 4), int(want[0][1] - 9), 8, 18)
b = (int(want[1][0] - 3), int(want[1][1] - 8), 7, 16)
cross = (int(want[2][0] - 4), int(want[2][1] - 9), 8, 18)
shift = lambda box: (box[0] - 50, box[1], box[2], box[3])  # noqa: E731
python = [
    ours([(a, GREEN), (b, GREEN), (cross, RED)], want),
    ours([(cross, RED)], want),
    ours([(a, GREEN), (b, RED)], want),
    ours([((a[0], a[1], a[2], a[3]), 0), (b, GREEN)], want),
    ours([(shift(a), GREEN), (shift(b), GREEN), (shift(cross), GREEN)], want),
    ours([((10, 10, 8, 18), GREEN)], want),
]
assert [int(v) for v in lines[-1].split()] == python, (lines[-1], python)
print('signal map C++ = Python')
