"""The driver without ROS: silent until it can drive, one rule for speed (the lowest limit wins and names itself), and
the status the planner reports. python3 tests/test_driver.py"""

import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from driver import Driver, Settings  # noqa: E402
from junction import Stage  # noqa: E402

SETTINGS = Settings(
    cruise_mps=20 / 3.6, cam_height_m=0.0, steer=False, stop_line=False, use_lidar=True, use_odom=True, net_check_m=0.0
)


def drive(driver, t, speed=5.0, obstacle_m=None):
    """One cycle: speedometer, LiDAR (an object obstacle_m ahead of the bumper, or none), an empty camera result."""
    driver.speedometer(speed, t)
    points = np.zeros((0, 3), np.float32)
    if obstacle_m is not None:
        points = np.array([[3.85 + obstacle_m + 0.05 * i, 0.0, 0.5] for i in range(5)], np.float32)
    driver.lidar_scan(points, t, t)
    driver.detections((int(t), 0), t, [], t)
    return driver.step(t)


d = Driver(SETTINGS)
assert not d.ready()
assert d.camera(284.1, 284.1, 320.0, 176.0, 352) and not d.camera(284.1, 284.1, 320.0, 176.0, 352)
assert not d.ready()  # no speedometer yet
d.speedometer(0.0, 1.0)
assert d.ready()

# empty road: the planner's own command goes through
command, status = drive(d, 1.1)
assert command.reason == 'cruise' and command.speed > 0 and command.steer == 0.0, command
assert status['state'] == 'DRIVE' and status['junction'] is None and status['held'] is None
assert status['lidar'] == {'gap': None, 'y': None, 'object_speed': None}
json.dumps(status)  # what the node publishes

# something the camera does not name, right ahead: the LiDAR lowers the speed and says why
command, status = drive(d, 1.2, obstacle_m=4.0)
assert command.speed == 0.0 and command.reason == 'lidar brake', command
assert status['reason'] == 'lidar brake' and status['lidar']['gap'] == 4.0

# a silent LiDAR stops the car
d.speedometer(5.0, 2.0)
d.detections((2, 0), 2.0, [], 2.0)
command, _ = d.step(2.0)
assert command.speed == 0.0 and command.reason == 'no lidar', command
print('driver checks passed')

# the route on the map: a standing car's lane messages carry no fit (the lines are under the bonnet), yet the map's path through the
# junction must be placed from the last lane it saw (6 Dec: it was not, and the car crossed on the painted lane's guess)
import os as _os  # noqa: E402

_map = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..', 'config', 'maps', 'sf_map.json')
mapped = Driver(
    Settings(20 / 3.6, 0.0, True, True, True, True, 0.0, 'none', _map, '419633751_1,0.0', '255168047_1,40.0')
)
assert mapped.guide is not None and mapped.guide.current().dir == 's'
mapped.speed_t = 0.0
mapped.junction.approach.see(10.0, 0.0, 0.0, True)
mapped.junction.approach.see(10.0, 0.0, 0.2, True)
mapped.junction.move_by(5.6, 0.0, 0.0)
assert mapped.junction.state == Stage.WAITING
mapped.lane_seen({'stamp': 1.0, 'fit': (0.3, 0.0, 0.0, 1.75), 'stop': None, 'arm': None}, 1.0)
assert mapped.junction.map_path is not None  # placed from this message's lane
mapped.junction.map_path = None
mapped.lane_seen({'stamp': 2.0, 'fit': None, 'stop': None, 'arm': None}, 2.0)
assert mapped.junction.map_path is not None  # and from the last lane when the message has none
print('driver map route checks passed')
