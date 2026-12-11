"""StereoNet as a second opinion on a box's distance: it may only bring an object nearer."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from stereo_geom import nearer_check, net_distance  # noqa: E402

depth = np.full((352, 640), 40000, np.uint16)  # background 40 m
depth[150:250, 300:400] = 9000  # something 9 m away
box = (300, 150, 100, 100)
assert abs(net_distance(depth, box) - 9.0) < 1e-6
assert nearer_check(14.0, depth, box, 22) == 9.0  # ours too far: brought nearer
assert nearer_check(6.0, depth, box, 22) == 6.0  # never farther
assert nearer_check(30.0, depth, box, 22) == 30.0  # beyond the gate the network is not trusted
assert np.isnan(nearer_check(float('nan'), depth, box, 22))
assert nearer_check(14.0, None, box, 22) == 14.0  # no depth for this image
assert nearer_check(14.0, np.zeros_like(depth), box, 22) == 14.0  # no valid pixels
assert nearer_check(14.0, depth, (500, 20, 40, 40), 22) == 14.0  # only background there: stays
print('net check: ok')
