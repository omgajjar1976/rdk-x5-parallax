"""After a junction the lane remembered from BEFORE it must not overrule the camera. Town, 7 Dec: leaving a left turn the camera's (right)
lane differed from the remembered one, was distrusted, and the car steered hard off the road.   python3 tests/test_lane_handover.py"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from driver import Driver, Settings  # noqa: E402
from junction import Stage  # noqa: E402

d = Driver(
    Settings(
        cruise_mps=20 / 3.6,
        cam_height_m=0.0,
        steer=True,
        stop_line=True,
        use_lidar=False,
        use_odom=True,
        net_check_m=0.0,
    )
)
d.camera(284.1, 284.1, 320.0, 176.0, 352)
OUT = (-0.45, 0.41, 0.0, 2.69)  # the new road, still coming round to it: 3.6 m to the left at 10 m


def see(t, fit):
    d.odometry(0.0, 0.0, 0.0, 3.0, t)
    d.speedometer(3.0, t)
    d.lane_seen({'stamp': t, 'fit': fit, 'stop': None, 'arm': None}, t)


see(1.0, (0.0, 0.0, 0.0, 2.69))  # the straight lane before the junction is remembered
junction = d.junction
junction.state = Stage.CROSSING
junction.see_lane = lambda fit: setattr(junction, 'state', Stage.DONE)  # the handover itself is junction.py's business
see(1.5, OUT)
for k in range(5):
    junction.see_lane = lambda fit: None
    see(1.6 + 0.1 * k, OUT)
fit, source = d.lane_in_use(2.0, 2.0)
assert source == 'camera' and fit == OUT, (source, fit)
print('lane handover checks passed')
