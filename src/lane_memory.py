"""The lane carried on by odometry: where the lane the camera last measured lies NOW, from how the car has moved since. Pure (no ROS).

It is the second opinion on the camera's lane (double verification): while the camera sees the lane both agree, a camera lane far from
what the memory predicts (the neighbouring lane's lines taken for ours, a stray mark) is distrusted, and when the camera loses the lane the
memory steers, for a while, so that a queue of cars hiding the paint no longer stops the car (it did, for minutes). The LiDAR guard keeps
looking along whichever lane is used.

Car frame: x forward from the rear axle, y to the left. Pose: (x, y, heading) of the rear axle in the odometry frame."""

import math

import numpy as np

from lane_geom import centre_y

HOLD_M, HOLD_S = 40.0, 12.0  # the memory is good for this much driving and time after the camera's last agreeing lane
DISTRUST_M = 2.5  # a camera lane this far (at 10 m ahead) from the memory's is not ours: a lane is 5.4 m wide, the pose is good to a metre
EXTEND_FROM_M = 25.0  # the camera fits the lane this far; beyond it the lane is carried on straight
MIN_POINTS, MIN_SPAN_M = 8, 8.0


class LaneMemory:
    def __init__(self):
        self.anchor = None  # (fit, pose, time, travelled) of the last lane that was trusted

    def clear(self):
        self.anchor = None

    def anchor_at(self, fit, pose, t):
        self.anchor = (tuple(fit), tuple(pose), t)

    def predict(self, pose, t):
        """-> the remembered lane (c0, c1, c2, half) in the car frame at `pose`, or None when there is none or it is too old."""
        if self.anchor is None or pose is None:
            return None
        fit, p0, t0 = self.anchor
        if t - t0 > HOLD_S or math.hypot(pose[0] - p0[0], pose[1] - p0[1]) > HOLD_M:
            return None
        xs = np.arange(0.0, 25.0 + HOLD_M + 1.0, 1.0)
        near = np.minimum(xs, EXTEND_FROM_M)
        ys = fit[0] + fit[1] * near + fit[2] * near**2 + (xs - near) * (fit[1] + 2 * fit[2] * EXTEND_FROM_M)
        c0, s0 = math.cos(p0[2]), math.sin(p0[2])
        world_x, world_y = p0[0] + c0 * xs - s0 * ys, p0[1] + s0 * xs + c0 * ys
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = world_x - pose[0], world_y - pose[1]
        x, y = c * dx + s * dy, -s * dx + c * dy
        keep = (x >= 0.0) & (x <= 25.0)
        if keep.sum() < MIN_POINTS or np.ptp(x[keep]) < MIN_SPAN_M:
            return None
        c2, c1, c0 = np.polyfit(x[keep], y[keep], 2)
        return (float(c0), float(c1), float(c2), fit[3])

    @staticmethod
    def differs(camera, remembered):
        """How far the camera's lane is from the remembered one, sideways at 10 m ahead (m, left positive)."""
        return centre_y(camera, 10.0) - centre_y(remembered, 10.0)
