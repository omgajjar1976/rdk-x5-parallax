"""Lane tracker and pure pursuit on drawn roads of known shape: straight, off-centre, curves both ways, a crossing, no lines.
python3 tests/test_lane_geom.py"""

import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))
from lane_geom import HALF_M, LaneTracker, centre_y, pure_pursuit  # noqa: E402
from lane_scene import CX, CY, FWD, FX, H, render  # noqa: E402


def track(frames):
    t = LaneTracker(FX, FX, CX, CY, H, FWD)
    for f in frames:
        out = t.update(f)
    return out


for name, truth in (
    ('straight', (0.0, 0.0, 0.0)),
    ('car 0.6 m right of centre', (0.6, 0.0, 0.0)),
    ('heading 4 deg off', (0.0, -0.07, 0.0)),
):
    fit = track([render(*truth)] * 3)
    assert fit is not None, name
    err = max(abs(centre_y(fit, x) - centre_y((*truth, HALF_M), x)) for x in (8, 12, 16))
    print(f'{name:28s} centre error up to 16 m: {err:.3f} m')
    assert err < 0.12, (name, fit, err)
for sign in (1, -1):  # a bend that tightens to a 40 m radius
    frames = [render(0.0, 0.0, sign * k) for k in np.linspace(0.0, 1 / 80, 12)]
    fit = track(frames)
    assert fit is not None
    err = max(abs(centre_y(fit, x) - sign * x * x / 80) for x in (8, 12, 16))
    print(f'bend to R40 {"left " if sign > 0 else "right"}            centre error up to 16 m: {err:.3f} m')
    assert err < 0.3, (sign, fit, err)
fit = track([render(0.3, 0.0, 0.0, crossing=True)] * 3)
err = max(abs(centre_y(fit, x) - 0.3) for x in (8, 12, 16))
print(f'with crossing stripes        centre error up to 16 m: {err:.3f} m')
assert err < 0.15, (fit, err)
assert track([render(0, 0, 0, lines=False)]) is None  # no lines: no answer, never a guess
assert track([render(0, 0, 0, lines=False, crossing=True)]) is None
# steering: straight lane -> 0; centre to the left -> steer left (positive); a 40 m bend -> the bend's own angle
assert abs(pure_pursuit((0, 0, 0, HALF_M), 5.5)) < 1e-9
assert pure_pursuit((0.5, 0, 0, HALF_M), 5.5) > 0 > pure_pursuit((-0.5, 0, 0, HALF_M), 5.5)
assert abs(pure_pursuit((0, 0, 1 / 80, HALF_M), 5.5) - np.arctan(2.995 / 40)) < 0.006
assert 0.0 < pure_pursuit((9, 0, 0, HALF_M), 2.0) <= 0.5  # a far-off centre stays within the limit
from lane_geom import steering  # noqa: E402

good = (0.5, 0.0, 0.0, HALF_M)
assert (
    steering(good, 0.2, 5.0) == pure_pursuit(good, 5.0)
    and steering(good, 1.5, 5.0) is None
    and steering(None, 0.0, 5.0) is None
)
from lane_geom import lane_for  # noqa: E402

assert lane_for((good, 10.07), 10.0) == good  # next frame's lane arrived first: still our lane
assert lane_for((good, 9.5), 10.0) == good and lane_for((good, 8.5), 10.0) is None and lane_for(None, 10.0) is None

# a narrow city street (3.5 m): read right when the map's width is given, and not as a city lane without it
for c0, c1 in ((0.0, 0.0), (0.3, 0.01)):
    narrow = LaneTracker(FX, FX, CX, CY, H, FWD, lane_width_m=3.5)
    for _ in range(3):
        fit = narrow.update(render(c0, c1, 0.0, half=1.75))
    assert fit is not None and abs(fit[3] - 1.75) < 0.15 and abs(centre_y(fit, 10.0) - (c0 + 10 * c1)) < 0.15, fit
    wide = track([render(c0, c1, 0.0, half=1.75)] * 3)
    assert wide is None or abs(wide[3] - 1.75) > 0.15, wide

# after a turn the car may stand 1.2 m off the lane it last held: after 4 frames without a lane the search widens around it and finds the lane;
# and it is the lane next to the held one that is NOT taken (the neighbouring lane's lines are 5.4 m further)
stale = LaneTracker(FX, FX, CX, CY, H, FWD)
stale.set_prior((0.3, 0.0, 0.0, HALF_M))  # held 1.2 m to the side of the truth
found = [stale.update(render(1.5, 0.0, 0.0)) for _ in range(10)]
assert found[0] is None and any(f is not None for f in found), found  # not at once, but it does come back
assert abs(centre_y(found[-1], 12.0) - 1.5) < 0.15, found[-1]
next_lane = LaneTracker(FX, FX, CX, CY, H, FWD)
next_lane.set_prior((0.3, 0.0, 0.0, HALF_M))
for _ in range(10):
    answer = next_lane.update(
        render(1.5 + 5.38, 0.0, 0.0)
    )  # only the neighbouring lane is painted ahead: no answer for ours
assert answer is None or abs(centre_y(answer, 12.0) - (1.5 + 5.38)) > 1.0, answer
# the planner re-seeds the search from its held line every frame while crossing; that must not stop the wide search from starting
seeded = LaneTracker(FX, FX, CX, CY, H, FWD)
answers = []
for _ in range(10):
    seeded.set_prior((0.3, 0.0, 0.0, HALF_M))
    answers.append(seeded.update(render(1.5, 0.0, 0.0)))
assert answers[0] is None and answers[-1] is not None and abs(centre_y(answers[-1], 12.0) - 1.5) < 0.15, answers
# and the wide search gives nothing where there is no lane: crossing stripes alone are not one
bare = LaneTracker(FX, FX, CX, CY, H, FWD)
for _ in range(8):
    assert bare.update(render(0, 0, 0, lines=False, crossing=True)) is None
assert bare.misses >= 8
# a lock that holds is never given up for the wide search: a car 0.9 m off a good fit keeps its (narrow) tracking and the same answer
held = LaneTracker(FX, FX, CX, CY, H, FWD)
for f in [render(0.0, 0.0, 0.0)] * 3:
    held.update(f)
assert held.misses == 0
for lost in range(3):
    held.update(render(0, 0, 0, lines=False))
assert held.misses == 3 and held.update(render(0.0, 0.0, 0.0)) is not None and held.misses == 0

import os  # noqa: E402
import subprocess  # noqa: E402
import tempfile  # noqa: E402

lib = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cpp_build', 'libparallax_core.a')
if os.path.exists(lib):  # the C++ tracker gives the same answers, frame by frame
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    with tempfile.TemporaryDirectory() as tmp:
        cv2.imwrite(os.path.join(tmp, 'frame.png'), render(1.5, 0.0, 0.0))
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        build = subprocess.run(
            [
                'g++',
                '-std=c++17',
                '-O1',
                '-I',
                os.path.join(root, 'cpp', 'include'),
                os.path.join(root, 'tests', 'cpp', 'lane_acquire_check.cpp'),
                lib,
                '-o',
                os.path.join(tmp, 'check'),
                *flags,
            ],
            capture_output=True,
            text=True,
        )
        assert build.returncode == 0, build.stderr[-2000:]
        out = subprocess.run(
            [os.path.join(tmp, 'check'), os.path.join(tmp, 'frame.png')], capture_output=True, text=True, check=True
        ).stdout.split('\n')
    for cpp_answer, py_answer in zip(out, found):
        assert (cpp_answer == 'none') == (py_answer is None), (out, found)
        if py_answer is not None:
            assert max(abs(a - b) for a, b in zip(map(float, cpp_answer.split()), py_answer)) < 0.02, (
                cpp_answer,
                py_answer,
            )

print('lane checks passed')
