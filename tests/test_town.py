"""The town: every placement checked against its road network (sim/make_town_check.py) and the signal heads in its map: each lane into a
junction lists 12 heads, 2 of them its own for straight on (upright, straight) and 1 for a left turn (arrow), the driver reads them for the
lane the route takes. python3 tests/test_town.py"""

import os
import subprocess
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from driver import Driver, Settings  # noqa: E402
from signal_map import parse  # noqa: E402

done = subprocess.run(
    [sys.executable, 'make_town_check.py'], cwd=os.path.join(ROOT, 'sim'), capture_output=True, text=True
)
assert done.returncode == 0, done.stdout[-1500:]

d = Driver(
    Settings(
        20 / 3.6,
        0.0,
        True,
        True,
        True,
        True,
        0.0,
        'none',
        os.path.join(ROOT, 'config', 'maps', 'town_map.json'),
        'END_J01_W_J01_0,12.0',
        'J21_END_J21_E,20.0',
    )
)
step = d.guide.current()
assert step is not None and step.dir == 's' and step.lane.id == 'END_J01_W_J01_0', step and step.lane.id
straight = parse(step.lane.heads_s)
left = parse(step.lane.heads_l)
assert len(straight) == len(left) == 12
assert sum(h[3] for h in straight) == 2 and sum(h[3] for h in left) == 1
first = [h for h in straight if h[3]][0]
assert abs(first[0] - 7.21) < 0.05 and abs(first[1] + 4.21) < 0.05 and first[2] == 1.8, (
    first
)  # the right lane: pole 12.25 m right of the road's centre, 8.06 m of it the lane's
assert d._map_heads() == straight
# the camera's lane fit curves (-0.0038) on this straight lane: the map's path must not turn with it (it drifted 4 m in 93 m, drive of 6 Dec)
from guidance import Guide  # noqa: E402

points, _ = Guide.path(step, 5.4, (0.3032, -0.0028, -0.0038, 2.67))
assert abs(points[-1][1] - 0.04) < 0.2 and points[-1][0] > 90, points[-1]
# the destination (the road J00_J01, 40 m in): no cap while junctions are still to be made; after the last one the car brakes to stop there
assert d._goal_cap() is None
while d.guide.current():
    d.guide.advance()
d.junction.last_line = 100.0
goal = d.guide.goal_position(100.0)
d.junction.odo = goal - 20.0
assert 8.0 < d._goal_cap() < 10.0  # braking at 2 m/s2 from 20 m: 8.9 m/s
d.junction.odo = goal - 0.05
assert d._goal_cap() == 0.0

# the map-guided read: where the left arrow head is in the picture at J11's line, from the left lane (the head the car turns left by)
left = Driver(
    Settings(
        20 / 3.6,
        0.0,
        True,
        True,
        True,
        True,
        0.0,
        'none',
        os.path.join(ROOT, 'config', 'maps', 'town_map.json'),
        'END_J01_W_J01_1,12.0',
        'J02_J01,40.0',
    )
)
left.guide.advance()  # past J01: the next movement is J11's left turn
left.camera(284.1, 284.1, 320.0, 176.0, 352)
left.lane = ((-0.06, 0.012, -0.0005, 2.66), 0.0)
left.junction.approach.line = left.junction.odo + 4.35  # standing at the line
rois = left.head_rois()
assert rois is not None and len(rois) == 1, rois  # one head is ours for a left turn: the arrow
assert abs(rois[0][0] - 361) < 6 and abs(rois[0][1] - 98) < 6 and abs(rois[0][3] - 23.0) < 1.0, (
    rois
)  # (the picture put it at 363, 92)
left.junction.approach.line = None
left.junction.approach.expected = left.junction.odo + 4.35
wider = left.head_rois()
assert wider is not None and abs(wider[0][3] - 23.0 * 1.7) < 1.0, wider  # a predicted line: a larger region
assert (
    Driver(Settings(20 / 3.6, 0.0, True, True, True, True, 0.0, 'none', 'none', 'none', 'none')).head_rois() is None
)  # no map: nothing to read
print('town ok')
