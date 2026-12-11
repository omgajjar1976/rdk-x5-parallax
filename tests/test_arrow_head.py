"""A lit green arrow renders almost white at 22 x 8 px and its colour is lost; its place among the head's lamps still says which it is (9 Dec: a left
arrow read as nothing for its whole 6 s green, twice, in a taxi drive). The pictures are the region the car read, saved by HEAD_DUMP from that drive.
python3 tests/test_arrow_head.py"""

import os
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from junction_vision import AMBER, GREEN, RED, lit_lamp_position, read_region  # noqa: E402

WANT = {'green': GREEN, 'red': RED, 'amber': AMBER}
folder = os.path.join(HERE, 'data', 'arrow_head')
files = sorted(f for f in os.listdir(folder) if f.endswith('.png'))
assert len(files) >= 6, files
for name in files:
    img = cv2.imread(os.path.join(folder, name))
    want = WANT[name.split('_')[0]]
    assert lit_lamp_position(img) == want, (name, lit_lamp_position(img), want)
    h, w = img.shape[:2]
    assert read_region(img, w // 2, h // 2, 9, 23) == want, (name, read_region(img, w // 2, h // 2, 9, 23), want)
sky = cv2.cvtColor(
    cv2.merge(
        [
            cv2.UMat(90, 90, cv2.CV_8UC1).get() * 0 + 108,
            cv2.UMat(90, 90, cv2.CV_8UC1).get() * 0 + 120,
            cv2.UMat(90, 90, cv2.CV_8UC1).get() * 0 + 200,
        ]
    ),
    cv2.COLOR_HSV2BGR,
)
assert lit_lamp_position(sky) == 0 and lit_lamp_position(None) == 0  # nothing there
print('arrow head position checks passed')
