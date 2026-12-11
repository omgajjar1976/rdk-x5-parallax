"""A drawn flat road of known shape, as the left camera sees it, for the lane tests."""

import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from lane_geom import HALF_M  # noqa: E402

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
            for s in (half - 0.12, half + 0.12):  # double line on the left
                quad(x, x + 0.5, f(s), g(s), 0.12)
            if int(x / 3) % 2 == 0:  # dashes on the right
                quad(x, x + 0.5, f(-half), g(-half), 0.15)
    return img
