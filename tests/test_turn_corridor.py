"""Setting off into a turn, who is "in our lane" is judged against the turn's PATH, not a parabola fitted to it: the parabola swings metres off a
sharp turn, and the car waiting in the NEXT lane (cut off at the picture's edge) braked ours for 1.4 s just past the stop line (10 Dec).
python3 tests/test_turn_corridor.py"""

import math
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from junction import Crossing  # noqa: E402
from planner_logic import Planner  # noqa: E402


def turn(side, lead, radius=6.0):
    """The car at the origin facing +x: `lead` m straight, a quarter turn (side -1 right, +1 left), then straight."""
    pts = [(float(i), 0.0) for i in range(int(lead) + 1)]
    for k in range(1, 13):
        a = math.pi / 2 * k / 12
        pts.append((lead + radius * math.sin(a), side * radius * (1 - math.cos(a))))
    x, y = pts[-1]
    return pts + [(x, y + side * j) for j in range(1, 40)]


def crossing_with(path):
    c = Crossing()
    c.path, c.path_half = path, 2.69
    return c


def planner():
    return Planner(fx=284.0, fy=284.0, cx=320.0, img_h=352, cruise_mps=5.56, cam_height_m=0.0, cy=176.0)


SIDE_CAR = (0, 199, 87, 80)  # the board's box of the car waiting in the next lane (route drives, 10 Dec), 4.71 m
bad = []
for lead in (4, 6, 8, 10):
    c = crossing_with(turn(-1, lead))
    p = planner()
    p.lane = c.virtual_lane()
    bad.append(p._in_lane(SIDE_CAR, 4.71))
    p.path = c.path_ahead()
    assert not p._in_lane(SIDE_CAR, 4.71), ('side car in our lane along the path', lead)
    assert p._in_lane((290, 180, 60, 40), 4.0), 'a car straight ahead on the path is in it'
assert any(bad), ('the parabola alone should show the fault for some turn', bad)
# along the bend itself: a car where the turn goes (right of the camera axis, 9 m on) is in the path
c = crossing_with(turn(-1, 4))
p = planner()
p.path = c.path_ahead()
on_bend = p._lane_right(7.0)
assert 0.8 < on_bend < 4.0, on_bend
print('turn corridor checks passed', bad)
