"""Positions along the test straight: s metres ahead of the car's start, d metres to its left. Used so that test
objects and end conditions are written the same way in every world."""

import math


def to_world(start, s, d=0.0):
    """start = (x, y, yaw) of the car."""
    x, y, yaw = start
    return x + s * math.cos(yaw) - d * math.sin(yaw), y + s * math.sin(yaw) + d * math.cos(yaw)


def along(start, x, y):
    """Metres ahead of the start of the point (x, y), measured along the car's starting direction."""
    return (x - start[0]) * math.cos(start[2]) + (y - start[1]) * math.sin(start[2])
