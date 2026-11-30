#!/usr/bin/env python3
"""Per-box stereo distance: the C++ library against the Python version (8 threads) on the same frames and boxes.
    tools/build_native.sh && python3 benchmarks/bench_stereo.py
Data: simulator stereo pairs (left on top of right, 640x352 each) and the boxes the board detected in them."""
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
import stereo_geom  # noqa: E402
from stereo_geom import box_disparity, box_disparity_py  # noqa: E402

assert stereo_geom.NATIVE, 'build the library first: tools/build_native.sh'
cases = [(int(l.split()[0]), np.array(l.split()[1:], float)) for l in open(os.path.join(HERE, 'data', 'boxes.txt'))]
img = {}
for f, _ in cases:
    if f not in img:
        a = cv2.imread(os.path.join(HERE, 'data', f'sim_pair_{f:02d}.png'), cv2.IMREAD_GRAYSCALE)
        img[f] = (a[:352], a[352:])
cv2.setNumThreads(1)
pool = ThreadPoolExecutor(os.cpu_count())


def run(fn, rounds=8):
    per_frame, results = {}, []
    for r in range(rounds):
        t = {}
        for f, box in cases:
            start = time.perf_counter()
            out = fn(*img[f], box, max_disp=66, pool=pool)
            t[f] = t.get(f, 0) + 1e3 * (time.perf_counter() - start)
            if r == 0:
                results.append(out)
        if r:                                       # the first round warms up
            for k, v in t.items():
                per_frame.setdefault(k, []).append(v)
    ms = [np.median(v) for v in per_frame.values()]
    return np.median(ms), np.percentile(ms, 95), results


pm, p95, py = run(box_disparity_py)
cm, c95, cc = run(box_disparity)
same = sum((a[0] is None) == (b[0] is None) and a[2] == b[2] for a, b in zip(py, cc))
worst = max((abs(a[0] - b[0]) for a, b in zip(py, cc) if a[0] is not None and b[0] is not None), default=0.0)
print(f'{len(img)} frames, {len(cases)} boxes, {os.cpu_count()} cores | per frame, median (p95) ms')
print(f'  Python, {os.cpu_count()} threads     {pm:7.1f} ({p95:.1f})')
print(f'  C++ library, 1 thread  {cm:7.1f} ({c95:.1f})   {pm / cm:.1f}x faster')
print(f'  same result {same}/{len(cases)}, largest disparity difference {worst:.6f} px')
