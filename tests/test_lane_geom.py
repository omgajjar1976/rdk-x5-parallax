"""Lane tracker and pure pursuit on drawn roads of known shape: straight, off-centre, curves both ways, a crossing, no lines.
    python3 tests/test_lane_geom.py"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from lane_geom import HALF_M, LaneTracker, centre_y, pure_pursuit  # noqa: E402

FX, CX, CY, H, FWD = 284.109, 320.0, 176.0, 1.70, 1.72


def render(c0, c1, c2, half=HALF_M, crossing=False, lines=True):
    """Camera view of a flat road with two lines (the right one dashed), by projecting small ground quads."""
    img = np.full((352, 640), 35, np.uint8)
    img[:176] = 110

    def quad(x0, x1, ya0, ya1, width, grey=200):
        pts = [(x0, ya0 + width / 2), (x1, ya1 + width / 2), (x1, ya1 - width / 2), (x0, ya0 - width / 2)]
        uv = [(CX - FX * y / (x - FWD), CY + FX * H / (x - FWD)) for x, y in pts]
        cv2.fillConvexPoly(img, (np.array(uv) * 16).round().astype(np.int32), grey, cv2.LINE_AA, 4)

    if crossing:
        for y in np.arange(-8.0, 8.1, 2.0):
            quad(12.0, 15.0, y, y, 0.9, 170)
    if lines:
        for x in np.arange(4.0, 40.0, 0.5):
            f = lambda s, dx=x: c0 + c1 * dx + c2 * dx * dx + s
            g = lambda s: c0 + c1 * (x + 0.5) + c2 * (x + 0.5) ** 2 + s
            for s in (half - 0.12, half + 0.12):                     # double line on the left
                quad(x, x + 0.5, f(s), g(s), 0.12)
            if int(x / 3) % 2 == 0:                                  # dashes on the right
                quad(x, x + 0.5, f(-half), g(-half), 0.15)
    return img


def track(frames):
    t = LaneTracker(FX, FX, CX, CY, H, FWD)
    for f in frames:
        out = t.update(f)
    return out


for name, truth in (('straight', (0.0, 0.0, 0.0)), ('car 0.6 m right of centre', (0.6, 0.0, 0.0)),
                    ('heading 4 deg off', (0.0, -0.07, 0.0))):
    fit = track([render(*truth)] * 3)
    assert fit is not None, name
    err = max(abs(centre_y(fit, x) - centre_y((*truth, HALF_M), x)) for x in (8, 12, 16))
    print(f'{name:28s} centre error up to 16 m: {err:.3f} m')
    assert err < 0.12, (name, fit, err)
for sign in (1, -1):                                                 # a bend that tightens to a 40 m radius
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
assert track([render(0, 0, 0, lines=False)]) is None                 # no lines: no answer, never a guess
assert track([render(0, 0, 0, lines=False, crossing=True)]) is None
# steering: straight lane -> 0; centre to the left -> steer left (positive); a 40 m bend -> the bend's own angle
assert abs(pure_pursuit((0, 0, 0, HALF_M), 5.5)) < 1e-9
assert pure_pursuit((0.5, 0, 0, HALF_M), 5.5) > 0 > pure_pursuit((-0.5, 0, 0, HALF_M), 5.5)
assert abs(pure_pursuit((0, 0, 1 / 80, HALF_M), 5.5) - np.arctan(2.995 / 40)) < 0.006
assert 0.0 < pure_pursuit((9, 0, 0, HALF_M), 2.0) <= 0.5          # a far-off centre stays within the limit
from lane_geom import steering  # noqa: E402
good = (0.5, 0.0, 0.0, HALF_M)
assert steering(good, 0.2, 5.0) == pure_pursuit(good, 5.0) and steering(good, 1.5, 5.0) is None and steering(None, 0.0, 5.0) is None
from lane_geom import lane_for  # noqa: E402
assert lane_for((good, 10.07), 10.0) == good                       # next frame's lane arrived first: still our lane
assert lane_for((good, 9.5), 10.0) == good and lane_for((good, 8.5), 10.0) is None and lane_for(None, 10.0) is None
print('lane checks passed')
