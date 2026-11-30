"""The C++ box distance must give what the Python one gives: synthetic pairs, edge boxes, plain areas, odd settings.
Skipped when the library is not built (tools/build_native.sh).   python3 tests/test_native_stereo.py [-v]"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
import stereo_geom  # noqa: E402
from stereo_geom import box_disparity, box_disparity_py  # noqa: E402

if stereo_geom.NATIVE is None:
    print('native stereo checks skipped: library not built (tools/build_native.sh)')
    sys.exit(0)
rng = np.random.default_rng(7)
cases = worst = flips = 0


def compare(L, R, box, **kw):
    global cases, worst, flips
    a, b = box_disparity(L, R, box, **kw), box_disparity_py(L, R, box, **kw)
    cases += 1
    if (a[0] is None) != (b[0] is None) or a[2] != b[2]:
        flips += 1
        if '-v' in sys.argv:
            print('differs:', box, kw, 'C++', a, 'Python', b)
        return
    if a[0] is not None:
        worst = max(worst, abs(a[0] - b[0]), abs(a[1] - b[1]))


for w, h in ((640, 352), (1280, 1088)):
    for texture in (1.5, 0.0, 6.0):                     # smooth, raw noise, very smooth (many plain patches)
        base = rng.integers(0, 255, (h, w + 300), np.uint8)
        base = cv2.GaussianBlur(base, (0, 0), texture) if texture else base
        if texture:
            base = cv2.normalize(base, None, 0, 255, cv2.NORM_MINMAX)
        for shift in (3, 12, 41, 63):
            L, R = base[:, 100:100 + w].copy(), base[:, 100 + shift:100 + shift + w].copy()
            noisy = np.clip(R.astype(int) + rng.integers(-6, 7, R.shape), 0, 255).astype(np.uint8)
            boxes = [(0, 0, 40, 6), (w - 6, h - 12, w, h), (0, 0, w, h), (-4.0, -3.0, 55.5, 71.2)]
            for _ in range(25):
                x0, y0 = rng.uniform(-10, w - 20), rng.uniform(-10, h - 20)
                boxes.append((x0, y0, x0 + rng.uniform(4, 300), y0 + rng.uniform(4, 250)))
            for bx in boxes:
                compare(L, noisy, np.array(bx, float), max_disp=66 if w == 640 else 260)
            compare(L, noisy, np.array(boxes[-1], float), max_disp=66, grid=5)
            compare(L, noisy, np.array(boxes[-2], float), max_disp=20, half=4)
flat = np.full((352, 640), 90, np.uint8)
compare(flat, flat, np.array((100, 100, 200, 200), float), max_disp=66)
L = rng.integers(0, 255, (352, 640), np.uint8)
compare(L[:, :320], L[:, 320:], np.array((50, 50, 250, 250), float), max_disp=66)        # views that are not contiguous
print(f'{cases} cases | different patch count or presence: {flips} | largest difference in median/spread: {worst:.6f} px')
assert flips <= cases * 0.002 and worst < 0.01, (flips, cases, worst)
print('native stereo checks passed')
