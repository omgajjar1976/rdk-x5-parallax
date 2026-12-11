"""The road seen when the car squats on its springs (a flat sheet just above the ground cut) is not an obstacle; a box and a low brick with a
face still are. The scan is from a drive (10 Dec: a 0.4 s brake in the middle of turns).   python3 tests/test_lidar_road.py"""

import os
import sys

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from lidar_geom import nearest  # noqa: E402

road = np.load(os.path.join(ROOT, 'tests', 'data', 'lidar_road_under_squat.npy'))
assert nearest(road) is None, nearest(road)


def face(x, height, bottom=0.12):
    return np.array([(x, y, z) for y in np.linspace(-0.2, 0.2, 5) for z in np.linspace(bottom, height, 4)], np.float32)


box = nearest(np.vstack([road, face(8.0, 1.7, 0.2)]))
assert box is not None and 3.5 < box[0] < 4.6, box
brick = nearest(face(7.0, 0.22))
assert brick is not None, 'a 22 cm face varies in height: not road'
assert nearest(face(20.0, 0.55, 0.55)) is not None, 'one scan layer on a car far ahead (flat, but high)'
print('lidar road checks passed')
