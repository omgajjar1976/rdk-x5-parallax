"""The traffic service: a vehicle standing mid-road blocks that road after a while; a queue at the signal or moving cars do not.
python3 tests/test_traffic_feed.py"""

import json
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'sim', 'controllers', 'ros_bridge'))
from traffic_feed import BLOCKED_AFTER_S, TrafficFeed  # noqa: E402

lanes = json.load(open(os.path.join(ROOT, 'config', 'maps', 'town_map.json')))['lanes']
lane = next(x for x in lanes if x['id'] == 'J11_J21_0')
(ax, ay), (bx, by) = lane['shape'][0], lane['shape'][-1]
at = lambda s: (ax + (bx - ax) * s / (bx - ax), ay)  # s metres along the (east-west) lane
queue_lane = next(x for x in lanes if x['id'] == 'J01_J11_0')
queue = (queue_lane['shape'][-1][0] - 8.0, queue_lane['shape'][-1][1])

feed = TrafficFeed(lanes)
out = {}
for k in range(int(BLOCKED_AFTER_S) + 5):
    t = float(k)
    out = feed.update({'parked': at(18.0), 'queued': queue, 'moving': (-70.0 + 3.0 * k, -2.69)}, t)
    assert (out == {}) if t < BLOCKED_AFTER_S else True, (t, out)
assert out == {'J11_J21': 0.3}, out
assert feed.update({'queued': queue}, t + 1.0) == {}  # gone: open again
print('traffic feed checks passed')
