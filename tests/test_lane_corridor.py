"""On a bend, "in our lane" must follow the lane: a car in the next lane is not in our way, a car ahead round the bend is.
    python3 tests/test_lane_corridor.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import BUMPER_M, CAM_FORWARD_M, Obj, Planner  # noqa: E402

FX, CX = 284.109, 320.0
BEND = (0.0, 0.0, 1 / 80, 2.69)                      # left bend, 40 m radius


def car_at(z, right_m, width=2.0):
    """A car's box: its middle right_m metres right of the camera axis, z metres ahead of the camera."""
    u = CX + FX * right_m / z
    w, h = FX * width / z, FX * 1.5 / z
    return Obj('car', (u - w / 2, 176.0, w, h), z)


def in_lane(lane, obj):
    p = Planner(FX, FX, CX, 352, 5.56)
    p.lane = lane
    p.odometry(0.9, 5.0)
    p.odometry(1.0, 5.0)
    p.see([obj], 1.0, arrived=1.0)
    return bool(p.seen)


for z in (8.0, 12.0, 15.0):
    middle = 0.04 - (z + CAM_FORWARD_M) ** 2 / 80    # our lane's middle there, right of the camera axis (negative: left)
    ours, next_lane = car_at(z, middle), car_at(z, middle + 5.38)
    assert in_lane(BEND, ours), ('a car ahead round the bend was not seen as in our lane', z)
    assert not in_lane(BEND, next_lane), ('a car in the next lane was taken as in our way', z)
    print(f'{z:4.0f} m: our lane middle {-middle:.1f} m left of the axis | with the lane: ours in, next lane out | '
          f'straight-road check: ours {"in" if in_lane(None, ours) else "MISSED"}, next lane {"IN (false)" if in_lane(None, next_lane) else "out"}')
# straight lane: the corridor is what it was
for right in (-5.4, -2.0, 0.0, 2.0, 5.4):
    assert in_lane((0.0, 0.0, 0.0, 2.69), car_at(12.0, right)) == in_lane(None, car_at(12.0, right)), right
assert BUMPER_M == 2.13
print('lane corridor checks passed')
