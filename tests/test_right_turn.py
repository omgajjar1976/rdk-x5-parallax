"""The town's right turn: the planned path and the car (the car's own path and steering code on a bicycle model that matches the recorded
turns: commands 0.2 s late, steering lag 0.25 s, path laid 0.9 m late) against the corner kerb and the lane turned into.
Town, 7 Dec: with a 7 m arc the path passed 0.83 m from a 14 cm kerb and the car's side is 1.07 m out; the LiDAR rightly stopped it there.
python3 tests/test_right_turn.py"""

import math
import os
import sys
from collections import deque

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from car import WHEELBASE_M  # noqa: E402
from guidance import Guide  # noqa: E402
from junction import Crossing, resample  # noqa: E402
from route_map import RouteMap  # noqa: E402

route = RouteMap.load(os.path.join(ROOT, 'config', 'maps', 'town_map.json')).route(
    'END_J01_W_J01_0', 12.0, 'J01_J00', 20.0
)
step = Guide(route, 12.0, 20.0).steps[0]
assert step.dir == 'r'
stop, yaw, _ = Guide._anchor(step.lane)
KERB = (
    -79.0 - 10.7,
    -10.7,
)  # the corner of the pavement at J01 (measured with the car's LiDAR): x and y both below this is kerb
LANE_X = -79.0 - 8.06  # the centre of the lane turned into
LINE_X, SPEED, DELAY_S, LAG_S, PLACED_LATE_M, DT = 15.0, 2.6, 0.2, 0.25, 0.9, 0.05


def to_kerb(x, y):
    dx, dy = x - KERB[0], y - KERB[1]
    return math.hypot(max(dx, 0.0), max(dy, 0.0)) if (dx > 0 or dy > 0) else -min(-dx, -dy)


local, _ = Guide.path(step, LINE_X, (0.0, 0.0, 0.0, 2.69))
local = resample(local, 1.0)
car = Crossing()
car.x, car.y, car.th = stop[0] - LINE_X * math.cos(yaw), stop[1] - LINE_X * math.sin(yaw), yaw
path_clear = min(to_kerb(car.x + x, car.y + y) for x, y in local)
car.path = [(car.x + (x + PLACED_LATE_M if x > 0.5 else x), car.y + y) for x, y in local]
steer, clear, off, queue = 0.0, math.inf, 0.0, deque([0.0] * int(round(DELAY_S / DT)))
while car.y > -27.0:
    queue.append(car.path_steering(SPEED))
    steer += (queue.popleft() - steer) * DT / LAG_S
    car.x += SPEED * math.cos(car.th) * DT
    car.y += SPEED * math.sin(car.th) * DT
    car.th += SPEED / WHEELBASE_M * math.tan(steer) * DT
    for k in range(20):  # the outline: from 1.0 m behind the rear axle to the bumper, 1.07 m to each side
        for side in (-1.07, 1.07):
            fx = -1.0 + 0.255 * k
            clear = min(
                clear,
                to_kerb(
                    car.x + fx * math.cos(car.th) - side * math.sin(car.th),
                    car.y + fx * math.sin(car.th) + side * math.cos(car.th),
                ),
            )
    if car.y < -14.0:
        off = max(off, abs(car.x - LANE_X))
    assert car.th > -3.0, 'the model lost the path'
print(
    f'path to kerb {path_clear:.2f} m, body to kerb {clear:+.2f} m, furthest from the lane centre after the turn {off:.2f} m'
)
assert path_clear > 1.2, path_clear  # 0.83 m with the 7 m arc
assert clear > 0.45, clear
assert off < 1.4, off
print('right turn checks passed')
