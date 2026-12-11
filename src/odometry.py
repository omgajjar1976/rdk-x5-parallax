"""Where the car has gone, from its own sensors: distance from the rear wheels, heading from the gyro. Pure (no ROS).

A gyro reads a small constant offset that would turn into a heading drift; it is learnt whenever the wheels stand still."""

import math

from car import WHEEL_RADIUS_M

STILL_READINGS = 25  # wheels unmoved this many readings in a row (0.5 s): standing. One unmoved reading is
# not enough: an encoder steps, so a crawling car shows no change now and then
BIAS_GAIN = 0.02  # how fast the standstill average follows
BIAS_MAX = 0.05  # rad/s: a gyro's offset is smaller than this; anything faster is the car turning


class Odometry:
    def __init__(self):
        self.x = self.y = self.th = self.distance = 0.0
        self.bias, self.bias_n = 0.0, 0
        self.wheels, self.quiet = None, STILL_READINGS  # the car starts standing

    @property
    def still(self):
        return self.quiet >= STILL_READINGS

    def gyro(self, rate, dt):
        """rate: yaw rate (rad/s, left positive) over the last dt seconds."""
        if self.still and abs(rate - self.bias) < BIAS_MAX:  # (the first readings of a departure still look still)
            self.bias_n += 1
            self.bias += (rate - self.bias) * max(BIAS_GAIN, 1.0 / self.bias_n)  # a plain mean at first
        elif 0.0 < dt < 0.5:
            self.th += (rate - self.bias) * dt

    def wheel(self, left, right):
        """Rear wheel angles (rad, cumulative). -> metres moved since the last reading."""
        if self.wheels is None:
            self.wheels = (left, right)
            return 0.0
        ds = (left - self.wheels[0] + right - self.wheels[1]) / 2.0 * WHEEL_RADIUS_M
        self.wheels = (left, right)
        self.quiet = self.quiet + 1 if ds == 0.0 else 0
        self.x += ds * math.cos(self.th)
        self.y += ds * math.sin(self.th)
        self.distance += ds
        return ds
