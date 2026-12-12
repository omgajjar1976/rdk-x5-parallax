"""Lane change (C++): builds tests/cpp/lane_change_check.cpp against cpp_build and runs it on the town map; skips without cpp_build.
python3 tests/test_lane_change.py"""

import os
import subprocess
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('skipped: C++ not built (tools/build_cpp.sh)')
    raise SystemExit(0)

with tempfile.TemporaryDirectory() as tmp:
    exe = os.path.join(tmp, 'check')
    flags = subprocess.run(['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True).stdout.split()
    build = subprocess.run(
        ['g++', '-std=c++17', '-O1', '-I', os.path.join(ROOT, 'cpp', 'include'),
         os.path.join(ROOT, 'tests', 'cpp', 'lane_change_check.cpp'), lib, '-o', exe, *flags],
        capture_output=True,
        text=True,
    )  # fmt: skip
    assert build.returncode == 0, build.stderr[-2000:]
    run = subprocess.run([exe, os.path.join(ROOT, 'config', 'maps', 'town_map.json')], capture_output=True, text=True)
    print(run.stdout.strip() or run.stderr.strip())
    assert run.returncode == 0
