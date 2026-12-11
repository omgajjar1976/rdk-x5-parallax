"""What goes into the lane network and what comes out of it, the same in Python and C++: the NV12 frame shrunk to the model's size, and the
mask made from its two score planes.   python3 tests/test_lane_io.py"""

import os
import subprocess
import sys
import tempfile

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from stereo_geom import lines_mask, nv12_resized  # noqa: E402

rng = np.random.default_rng(1)
y = cv2.GaussianBlur(rng.integers(0, 255, (352, 640), np.uint8), (0, 0), 2)
uv = rng.integers(100, 156, (176, 320, 2), np.uint8)
small = nv12_resized(y, uv, 176, 320)
assert small.shape == (176 * 3 // 2, 320) and small.dtype == np.uint8
assert abs(int(small[0, 0]) - int(round(y[:2, :2].mean()))) <= 1  # area average of the 2x2 block

scores = rng.normal(0, 1, (2, 176, 320)).astype(np.float32)
mask = lines_mask(scores, (352, 640))
assert mask.shape == (352, 640) and set(np.unique(mask)) <= {0, 255}
assert mask[0, 0] == (255 if scores[1, 0, 0] > scores[0, 0, 0] else 0) and mask[1, 1] == mask[0, 0]

lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('SKIP C++ parity: build first (tools/build_cpp.sh)')
else:
    with tempfile.TemporaryDirectory() as tmp:
        flags = subprocess.run(
            ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
        ).stdout.split()
        check = os.path.join(ROOT, 'tests', 'cpp', 'lane_io_check.cpp')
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
        y.tofile(os.path.join(tmp, 'y'))
        uv.tofile(os.path.join(tmp, 'uv'))
        scores.tofile(os.path.join(tmp, 'planar'))
        scores.transpose(1, 2, 0).tofile(os.path.join(tmp, 'interleaved'))
        subprocess.run([os.path.join(tmp, 'check'), tmp], check=True)
        got = np.fromfile(os.path.join(tmp, 'small'), np.uint8).reshape(small.shape)
        assert np.abs(got.astype(int) - small.astype(int)).max() <= 1, np.abs(got.astype(int) - small.astype(int)).max()
        for name in ('mask_planar', 'mask_interleaved'):
            assert np.array_equal(np.fromfile(os.path.join(tmp, name), np.uint8).reshape(mask.shape), mask), name
    print('C++ shrinks the frame and reads the scores the same')
print('lane io checks passed')
