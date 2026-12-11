"""Checks for hil_input's pure conversion: python3 tests/test_hil_input.py"""

import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from stereo_geom import bgr_pair_to_nv12, p3_metres_to_mm  # noqa: E402

W, H = 640, 352


def solid(b, g, r):
    return np.full((H, W, 3), (b, g, r), np.uint8)


# red left, blue right: catches swapped eyes AND swapped U/V (red would come back blue)
out = bgr_pair_to_nv12(solid(0, 0, 255), solid(255, 0, 0))
assert out.dtype == np.uint8 and out.size == W * (2 * H) * 3 // 2, out.size
y, uv = out[: W * 2 * H].reshape(2 * H, W), out[W * 2 * H :].reshape(H, W)
for eye, want in ((0, (0, 0, 255)), (1, (255, 0, 0))):
    one = np.vstack([y[eye * H : (eye + 1) * H], uv[eye * H // 2 : (eye + 1) * H // 2]])
    got = cv2.cvtColor(one, cv2.COLOR_YUV2BGR_NV12)[H // 2, W // 2].astype(int)
    assert np.abs(got - want).max() <= 4, (eye, got, want)

# geometry survives: a vertical edge stays on the same column in each eye's luma
left, right = solid(0, 0, 0), solid(0, 0, 0)
left[:, 300:], right[:, 288:] = 255, 255
y = bgr_pair_to_nv12(left, right)[: W * 2 * H].reshape(2 * H, W)
assert np.argmax(y[10] > 128) == 300 and np.argmax(y[H + 10] > 128) == 288

# the layout stereo_yolo_node.on_image reads: left UV is the first H/2 rows of the UV plane
a = bgr_pair_to_nv12(solid(0, 0, 255), solid(255, 0, 0))
left_uv = a[W * 2 * H :].reshape(H, W // 2, 2)[: H // 2]
assert left_uv.shape == (H // 2, W // 2, 2) and left_uv[0, 0, 1] > 200  # V high = red

# right P: bridge sends Tx = -fx*B in px*m, the stack (like mipi_cam) wants px*mm
fx = 284.109
p = [fx, 0.0, 320.0, -fx * 0.08, 0.0, fx, 176.0, 0.0, 0.0, 0.0, 1.0, 0.0]
q = p3_metres_to_mm(p)
assert abs(-q[3] / 1000.0 - fx * 0.08) < 1e-9 and abs(abs(q[3] / q[0]) - 80.0) < 1e-9
assert q[:3] == p[:3] and q[4:] == p[4:] and p[3] == -fx * 0.08  # input not modified

print('hil_input checks passed')
