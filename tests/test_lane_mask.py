"""The lane tracker fed by a segmentation network's line mask: same fit as from paint, the stop line is not a lane line, and the paint
finder takes over when the mask has nothing. python3 tests/test_lane_mask.py"""

import os
import subprocess
import sys
import tempfile

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))
from lane_geom import HALF_M, LaneTracker, centre_y  # noqa: E402
from lane_scene import CX, CY, FWD, FX, H, render  # noqa: E402


def mask_of(truth, half=HALF_M, stop_at=None):
    """What a network would give: its line pixels only, drawn thicker than the paint, and a stop line across the lane."""
    img = render(*truth, half=half)
    mask = np.where(img > 150, 255, 0).astype(np.uint8)
    mask[: int(CY) + 2] = 0
    mask = cv2.dilate(mask, np.ones((1, 3), np.uint8))
    if stop_at is not None:
        v = int(CY + FX * H / (stop_at - FWD))
        mask[v - 2 : v + 3, 200:440] = 255
    return mask


def track(mask, grey, frames=3):
    t = LaneTracker(FX, FX, CX, CY, H, FWD)
    for _ in range(frames):
        out = t.update(grey, mask)
    return out, t


blank = np.full(
    (352, 640), 35, np.uint8
)  # a picture the paint finder gets nothing from: the fit can only come from the mask
for name, truth, half in (
    ('straight', (0.0, 0.0, 0.0), HALF_M),
    ('car 0.6 m right of centre', (0.6, 0.0, 0.0), HALF_M),
    ('gentle bend', (0.0, 0.0, 0.003), HALF_M),
    ('lane 0.5 m wider than expected', (0.0, 0.0, 0.0), HALF_M + 0.25),
):
    fit, t = track(mask_of(truth, half), blank)
    assert fit is not None and t.source == 'network', (name, fit)
    err = max(abs(centre_y(fit, x) - centre_y((*truth, half), x)) for x in (8, 12, 16))
    print(f'{name:32s} centre {err:.3f} m, half width {fit[3]:.2f} (true {half:.2f})')
    assert err < 0.15 and abs(fit[3] - half) < 0.12, (name, fit)

# close to a stop line there is too little road before it for the network's lines: it gives no lane rather than a bent one, and the
# paint finder takes the frame
fit, t = track(mask_of((0.0, 0.0, 0.0), stop_at=13.0), blank)
assert fit is None, ('a fit from the junction beyond the stop line', fit)
fit, t = track(mask_of((0.0, 0.0, 0.0), stop_at=13.0), render(0.0, 0.0, 0.0))
assert t.source == 'paint' and abs(fit[0]) < 0.12 and abs(fit[1]) < 0.01, ('no fallback at the stop line', fit)


def junction_clutter(mask, at):
    """What the network draws at a junction: a stop line right across the lane and, beyond it, slanted bits that are not our lines."""

    def uv(x, y):
        return (int(CX - FX * y / (x - FWD)), int(CY + FX * H / (x - FWD)))

    mask[: uv(at, 0)[1]] = 0  # nothing of our lines inside the junction
    cv2.fillConvexPoly(mask, np.array([uv(at, 3.0), uv(at, -2.6), uv(at + 0.8, -2.6), uv(at + 0.8, 3.0)]), 255)
    for y in (3.4, 1.6, -1.2, -2.0):
        cv2.line(mask, uv(at + 1.5, y), uv(at + 6.0, y + 1.0), 255, 2)
    return mask


for at in (16.0, 19.0):
    fit, t = track(junction_clutter(mask_of((0.0, 0.0, 0.0)), at), blank)
    assert fit is not None and t.source == 'network', ('junction', at, fit)
    err = max(abs(centre_y(fit, x)) for x in (8, 12, 16))
    print(f'junction clutter at {at:4.1f} m          centre {err:.3f} m, heading {fit[1]:+.4f}')
    assert err < 0.08 and abs(fit[1]) < 0.006, ('junction clutter pulled the lane', at, fit)

fit, t = track(np.zeros((352, 640), np.uint8), render(0.0, 0.0, 0.0))
assert fit is not None and t.source == 'paint', ('no fallback', fit)
fit, t = track(None, render(0.0, 0.0, 0.0))
assert fit is not None and t.source == 'paint', ('no network', fit)

# the C++ tracker gives the same answers
root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
lib = os.path.join(root, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(root, 'tests', 'cpp', 'lane_mask_check.cpp')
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
        for name, mask, grey in (
            ('mask', mask_of((0.6, 0.0, 0.0)), blank),
            ('stop line', mask_of((0.0, 0.0, 0.0), stop_at=13.0), render(0.0, 0.0, 0.0)),
            ('junction', junction_clutter(mask_of((0.0, 0.0, 0.0)), 17.0), blank),
            ('empty mask', np.zeros((352, 640), np.uint8), render(0.0, 0.0, 0.0)),
        ):
            cv2.imwrite(os.path.join(tmp, 'mask.png'), mask)
            cv2.imwrite(os.path.join(tmp, 'grey.png'), grey)
            out = subprocess.run(
                [os.path.join(tmp, 'check'), os.path.join(tmp, 'grey.png'), os.path.join(tmp, 'mask.png')],
                capture_output=True,
                text=True,
                check=True,
            ).stdout.split()
            fit, t = track(mask, grey)
            assert out[0] == t.source, (name, out, t.source)
            assert max(abs(float(a) - b) for a, b in zip(out[1:], fit)) < 0.02, (name, out, fit)
        print('C++ gives the same lane')
print('ok')
