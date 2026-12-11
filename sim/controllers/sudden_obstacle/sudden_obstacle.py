"""A person-sized obstacle that appears in the ego car's lane without warning, for the emergency-braking test.

HIL_OBSTACLE=<m>: once the ego car has reached 4 m/s it is put <m> metres ahead of the car's front (in its lane) and stays there. Without the
variable it is parked under the ground, out of sight of every sensor."""

import math
import os

from controller import Supervisor

AHEAD_M = float(os.environ.get('HIL_OBSTACLE', '0') or 0)
FRONT_M = 3.85
robot = Supervisor()
step = int(robot.getBasicTimeStep())
ego = robot.getFromDef('WEBOTS_VEHICLE0')
box = robot.getFromDef('OBSTACLE')
placed = False
while robot.step(step) != -1:
    if not AHEAD_M or placed or ego is None or box is None:
        continue
    velocity = ego.getVelocity()
    if math.hypot(velocity[0], velocity[1]) >= 4.0:
        x, y, _ = ego.getPosition()
        yaw = math.atan2(ego.getOrientation()[3], ego.getOrientation()[0])
        reach = FRONT_M + AHEAD_M
        box.getField('translation').setSFVec3f([x + reach * math.cos(yaw), y + reach * math.sin(yaw), 0.85])
        placed = True
