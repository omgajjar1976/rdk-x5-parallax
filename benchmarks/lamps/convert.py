#!/usr/bin/env python3
"""python3 convert.py <out dir> <frames dir>...: the rendered PNGs -> raw stacked NV12 (640x704: left above right, the form the car receives)."""

import glob, os, sys
import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
from stereo_geom import bgr_pair_to_nv12  # noqa: E402

out = sys.argv[1]
os.makedirs(out, exist_ok=True)
for folder in sys.argv[2:]:
    for path in glob.glob(folder + '/*.png'):
        bgr = cv2.imread(path)[:, :, :3]
        pair = np.frombuffer(bytes(bgr_pair_to_nv12(bgr, bgr)), np.uint8)
        pair.tofile(
            os.path.join(out, os.path.basename(path)[:-4] + '.nv12')
        )  # left above right, like the camera driver
print(len(os.listdir(out)), 'frames')
