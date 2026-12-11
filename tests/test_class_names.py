"""The planner must know the road users by the names the detector really gives them (D-Robotics' label file says
'motorbike'): a motorbike ahead in our lane is braked for and waited for, like any two-wheeler.
python3 tests/test_class_names.py"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from planner_logic import Obj, Planner  # noqa: E402

FX, CX, CRUISE = 284.1, 320.0, 20 / 3.6


def ahead(cls, z):
    """An object in the middle of our lane at depth z."""
    w, h = 0.8 * FX / z, 1.5 * FX / z
    return Obj(cls, (CX - w / 2, 150.0, w, h), z)


for cls in ('motorbike', 'motorcycle', 'bicycle', 'person'):
    p = Planner(fx=FX, fy=FX, cx=CX, img_h=352, cruise_mps=CRUISE)
    p.see([ahead(cls, 8.0)], 1.0)
    d = p.decide(1.0)
    assert d.speed == 0.0 and d.reason == 'brake' and p.waiting, (cls, d)
print('class name checks passed')
