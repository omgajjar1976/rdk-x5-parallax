"""The C++ and Python route searches agree on 120 queries over both worlds (same cost, length, lanes, manoeuvres). Needs cpp_build;
skips without. python3 tests/test_route_map_cpp.py"""

import os
import random
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('skipped: C++ not built (tools/build_cpp.sh)')
    raise SystemExit(0)
from route_map import RouteMap  # noqa: E402

maps = {name: os.path.join(ROOT, 'config', 'maps', f'{name}_map.json') for name in ('city', 'sf')}
rng = random.Random(7)
queries = []
for name, path in maps.items():
    m = RouteMap.load(path)
    lanes, roads = sorted(m.lanes), sorted(m.road_lanes)
    for _ in range(60):
        lane = rng.choice(lanes)
        queries.append((path, lane, round(rng.uniform(0, m.lanes[lane].length), 1), rng.choice(roads), 0.0))
        queries[-1] = queries[-1][:4] + (round(rng.uniform(0, m.road_lanes[queries[-1][3]][0].length), 1),)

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
            os.path.join(ROOT, 'tests', 'cpp', 'route_check.cpp'),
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
    text = ''.join(f'{p} {l} {so} {g} {go}\n' for p, l, so, g, go in queries)
    lines = subprocess.run([exe], input=text, capture_output=True, text=True).stdout.splitlines()

assert len(lines) == len(queries), (len(lines), len(queries))
found = 0
loaded = {path: RouteMap.load(path) for path in maps.values()}
for (path, lane, start_off, goal, goal_off), line in zip(queries, lines):
    r = loaded[path].route(lane, start_off, goal, goal_off)
    if r is None:
        assert line == 'none', (lane, start_off, goal, goal_off, line)
        continue
    found += 1
    cost, length, lane_ids, *dirs = line.split()
    assert abs(float(cost) - r.cost_s) < 1e-4 and abs(float(length) - r.length_m) < 1e-4, (
        lane,
        start_off,
        goal,
        goal_off,
        line,
        r.cost_s,
        r.length_m,
    )
    assert lane_ids == ','.join(l.id for l in r.lanes), (lane, start_off, goal, goal_off)
    assert (dirs[0] if dirs else '') == ','.join(m['dir'] for m in r.manoeuvres(start_off)), (
        lane,
        start_off,
        goal,
        goal_off,
    )
assert found > 60, found
print(f'route search C++ = Python ({found} routes of {len(queries)} queries)')
