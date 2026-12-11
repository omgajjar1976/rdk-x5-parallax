"""The map says which heads are ours (the cross street's must be ignored). python3 tests/test_signal_map.py"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from junction_vision import GREEN, RED  # noqa: E402
from signal_map import expected, ours, parse  # noqa: E402

assert parse('') == [] and parse('none') == []
assert (
    parse('1,-6.4,2.4;3,-6.4,2.4') == [(1.0, -6.4, 2.4, True), (3.0, -6.4, 2.4, True)] == parse('1,-6.4,2.4/3,-6.4,2.4')
)
assert parse('2,5,2.4,0') == [(2.0, 5.0, 2.4, False)]

FX, CX, CY = 284.1, 320.0, 176.0
# the car stands in its lane, the line 4.5 m ahead of the rear axle, the lane straight; one head 1 m past the line, 6.4 m to the right
heads = parse('1,-6.4,2.4')
((u, v, w, h, _),) = expected(heads, 4.5, (0.0, 0.0, 0.0, 1.75), FX, FX, CX, CY)
z = 4.5 + 1.0 - 1.72
assert abs(u - (CX + FX * (6.4 + 0.04) / z)) < 1e-6 and abs(v - (CY - FX * (2.4 - 1.70) / z)) < 1e-6, (u, v)
assert u > 640, 'a head that far to the right is outside the picture'
near = parse('1,-3.0,2.4')  # a post 3 m to the right
((u, v, w, h, _),) = expected(near, 4.5, (0.0, 0.0, 0.0, 1.75), FX, FX, CX, CY)
assert 0 < u < 640 and v < CY, (u, v)

# the car stands 0.5 m left of the lane centre line and rotated 5 degrees: the head moves in the picture, the association follows
import math  # noqa: E402

fit = (0.5, math.tan(math.radians(5)), 0.0, 1.75)
((u2, v2, _, _, _),) = expected(near, 4.5, fit, FX, FX, CX, CY)
assert abs(u2 - u) > 20, (u, u2)

# two heads of ours and a cross street's head (it is in the map too, 3 m further right): only ours count
ours_map = parse('1,-3.0,2.4/3,-3.0,2.4/1,-6.0,2.4,0')
want = expected(ours_map, 4.5, (0.0, 0.0, 0.0, 1.75), FX, FX, CX, CY)
a = (int(want[0][0] - 4), int(want[0][1] - 9), 8, 18)
b = (int(want[1][0] - 3), int(want[1][1] - 8), 7, 16)
cross = (int(want[2][0] - 4), int(want[2][1] - 9), 8, 18)
assert ours([(a, GREEN), (b, GREEN), (cross, RED)], want) == GREEN  # the cross street's red does not matter
assert ours([(a, RED), (b, RED), (cross, GREEN)], want) == RED  # and its green does not release us
assert ours([(a, GREEN), (b, RED)], want) == 0  # our own heads disagree
assert ours([(cross, GREEN)], want) == 0  # none of ours seen: unknown
assert ours([(a, 0), (b, GREEN)], want) == GREEN  # an unreadable head says nothing
# the car's pose is a metre off, every head appears 50 px to the side: the detections still go to the right map heads
shift = lambda box: (box[0] - 50, box[1], box[2], box[3])  # noqa: E731
assert ours([(shift(a), GREEN), (shift(b), GREEN), (shift(cross), RED)], want) == GREEN
assert ours([(shift(a), RED), (shift(b), RED), (shift(cross), GREEN)], want) == RED
# a detection far from every map head is nobody's
assert ours([((10, 10, 8, 18), GREEN)], want) == 0
print('signal map checks passed')

# a far lamp near the line of sight of one of our heads is not that head: the match radius is the head's own size (J11 of the town, 6 Dec:
# a distant red lamp 57 px from our 23 px upright head made the green we read disagree with it, and the car never left)
from signal_map import ours as _ours  # noqa: E402

wanted_town = [(440.0, 152.0, 9.0, 23.0, True), (343.0, 88.0, 23.0, 9.0, True), (198.0, 88.0, 23.0, 9.0, False)]
green_ours = [((435, 140, 10, 23), 3), ((331, 84, 23, 9), 3)]
assert _ours(green_ours, wanted_town) == 3
assert _ours(green_ours + [((421, 96, 2, 3), 1)], wanted_town) == 3  # the distant lamp is nobody's: ignored
assert (
    _ours(green_ours + [((436, 150, 3, 3), 1)], wanted_town) == 0
)  # one on our own head that disagrees still stops us
print('signal map: head size radius ok')

# J11 of the town, 7 Dec: a distant 2 x 3 px red 36 px from our 23 px overhead head counted as ours and the car waited through its green.
# A blob that small counts only where it lies ON a head.
wanted_far = [(443.0, 173.0, 9.0, 23.0, True), (353.0, 98.0, 9.0, 23.0, True)]
seen = [((443, 152, 10, 23), 3), ((348, 87, 8, 23), 3), ((388, 98, 2, 3), 1)]
assert _ours(seen, wanted_far) == 3, _ours(seen, wanted_far)
assert _ours(seen[:2] + [((352, 100, 2, 3), 1)], wanted_far) == 0  # on the head itself it still counts
print('signal map: tiny far blobs ignored')
