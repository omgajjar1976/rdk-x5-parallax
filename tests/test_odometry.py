"""Distance from the wheels, heading from the gyro with its offset learnt at standstill."""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from odometry import Odometry, WHEEL_RADIUS_M  # noqa: E402

rng = np.random.default_rng(1)
BIAS, NOISE, DT = 0.008, 0.003, 0.02
o, wheel = Odometry(), 0.0
o.wheel(0, 0)
for _ in range(430):  # 8 s standing: the offset is learnt, nothing turns
    o.gyro(BIAS + rng.normal(0, NOISE), DT)
    o.wheel(wheel, wheel)
assert abs(o.bias - BIAS) < 0.001 and o.th == 0.0 and o.distance == 0.0
speed, yaw_rate = 5.0, 0.1  # 6 s on a left curve
for _ in range(300):
    wheel += speed * DT / WHEEL_RADIUS_M
    o.wheel(wheel, wheel)
    o.gyro(yaw_rate + BIAS + rng.normal(0, NOISE), DT)
assert abs(o.distance - 30.0) < 0.05 and abs(o.th - 0.6) < 0.01, (o.distance, o.th)
true_x, true_y = speed / yaw_rate * math.sin(0.6), speed / yaw_rate * (1 - math.cos(0.6))
assert math.hypot(o.x - true_x, o.y - true_y) < 0.2, (o.x - true_x, o.y - true_y)
c = Odometry()  # crawling: unmoved readings between encoder steps are not "standing"
c.wheel(0, 0)
for _ in range(100):  # stands first, as the car does
    c.gyro(0.0, DT)
    c.wheel(0, 0)
step = 2 * math.pi / 1024
for i in range(500):
    c.wheel(step * (i // 5), step * (i // 5))
    c.gyro(0.5, DT)
assert not c.still and abs(c.bias) < 0.03 and abs(c.th - 0.5 * DT * 500) < 0.3, (c.bias, c.th)
print('odometry checks passed')
