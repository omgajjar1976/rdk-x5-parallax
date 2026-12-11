"""The junction path from the map, placed on the car's measured lane. python3 tests/test_guidance.py"""

import math
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
sys.path.insert(0, os.path.join(ROOT, 'sim'))
import make_map  # noqa: E402
from guidance import Guide  # noqa: E402
from route_map import RouteMap  # noqa: E402

sf = RouteMap(make_map.export(os.path.join(ROOT, 'sim', 'worlds', 'rdk_sf_net', 'sumo.net.xml'), 'sf'))
assert sf.lanes['419633751_1'].stop_back_m == 8.75

route = sf.route('419633751_1', 5.0, '255168047_1', 40.0)
guide = Guide(route)
step = guide.current()
assert step.dir == 's' and step.signalled and step.lane.id == '419633751_1' and step.to_lane.id == '255168047_1_0'
assert not guide.arrived()

# the car stands 4.4 m behind the stop line, on the lane's line: the path starts at the car, runs on to the stop point 4.4 m ahead
# and then follows the map: along the lane to its end 8.75 m beyond the stop line, through the junction and on
points, half = Guide.path(step, 4.4, (0.0, 0.0, 0.0, 1.75))
assert points[0] == (0.0, 0.0), points[0]  # the path starts at the car
stop = next(p for p in points if p[0] >= 4.4 - 1e-9)
assert abs(stop[0] - 4.4) < 1.0 and abs(stop[1]) < 1e-9, stop
assert all(b[0] > a[0] for a, b in zip(points, points[1:])), 'always forward'
assert points[-1][0] > 4.4 + 8.75 + 20 and half == 1.75, (points[-1], half)
# the map says the exit lane lies about 2.5 m to the right of the entry lane's line: the path moves right through the junction
assert -4.0 < points[-1][1] < -1.0, points[-1]

# the same stop, the car 0.5 m left of the lane centre and turned 5 degrees: the path follows what the car measured
shifted, _ = Guide.path(step, 4.4, (0.5, math.tan(math.radians(5)), 0.0, 1.75))
assert shifted[0] == (0.0, 0.5), shifted[0]
at_stop = next(p for p in shifted if p[0] >= 4.4 - 1e-9)
assert abs(at_stop[1] - (0.5 + at_stop[0] * math.tan(math.radians(5)))) < 0.1, (
    at_stop
)  # it follows the measured lane to the stop point
rot = math.atan2(shifted[-1][1] - at_stop[1], shifted[-1][0] - at_stop[0]) - math.atan2(
    points[-1][1] - stop[1], points[-1][0] - stop[0]
)
assert abs(rot - math.radians(5)) < 0.03, math.degrees(rot)

# a right turn and a destination on the same road
right = Guide(sf.route('419633751_0', 5.0, '397145255', 10.0))
assert right.current().dir == 'r'
points, _ = Guide.path(right.current(), 4.4, (0.0, 0.0, 0.0, 1.75))
assert points[-1][1] < -3 and points[0] == (0.0, 0.0), points[-1]  # ends to the right of where it began
guide.advance()
assert guide.arrived() and guide.current() is None
assert Guide(sf.route('419633751_1', 5.0, '419633751', 20.0)).arrived()
print('guidance checks passed')
