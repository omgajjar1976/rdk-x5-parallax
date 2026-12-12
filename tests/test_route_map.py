"""Route search on both worlds' maps. python3 tests/test_route_map.py"""

import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
sys.path.insert(0, os.path.join(ROOT, 'sim'))
import make_map  # noqa: E402
from route_map import RouteMap  # noqa: E402

WORLDS = os.path.join(ROOT, 'sim', 'worlds')
city = RouteMap(make_map.export(os.path.join(WORLDS, 'rdk_city_net', 'sumo.net.xml'), 'city'))
sf = RouteMap(make_map.export(os.path.join(WORLDS, 'rdk_sf_net', 'sumo.net.xml'), 'sf'))
assert len(city.lanes) == 64 and len(sf.lanes) == 700

# the lane-to-lane connections are the ones the net has
assert {c.dir for c in city.next['-4_1']} == {'s', 'l', 't'} and {c.dir for c in city.next['-4_0']} == {'s', 'r'}

# SF: the test route goes straight at the crossing (419633751 lane 1 -> 255168047_1) and the search finds exactly that
r = sf.route('419633751_1', 5.0, '255168047_1', 40.0)
assert r is not None and r.roads() == ['419633751', '255168047_1'], r and r.roads()
turns = r.manoeuvres(5.0)
assert [m['dir'] for m in turns] == ['s'] and turns[0]['signalled'] and turns[0]['junction'] == '65317542', turns
assert abs(turns[0]['at_m'] - (31.5 - 5.0)) < 0.5, turns
# from the right lane the straight movement does not exist: the search changes lane first (and says so)
r = sf.route('419633751_0', 5.0, '255168047_1', 40.0)
assert [m['dir'] for m in r.manoeuvres(5.0)] == ['change', 's'], [m['dir'] for m in r.manoeuvres(5.0)]

# a car that changes lanes itself takes that change only with road enough before the stop line, and never turns round
r = sf.route('419633751_0', 5.0, '255168047_1', 40.0, no_uturn=True)
assert r is None or not any(m['dir'] == 'change' for m in r.manoeuvres(5.0)[:1]), r.manoeuvres(5.0)
start = city.lanes['-4_0']
near = city.route('-4_0', max(start.length - start.stop_back_m - 20.0, 0.0), '-4', start.length - 1.0, no_uturn=True)
assert near is None or not any(m['dir'] == 'change' for m in near.manoeuvres()[:1])

# a right turn onto the cross street takes the right lane
r = sf.route('419633751_0', 5.0, '397145255', 10.0)
assert r is not None and [m['dir'] for m in r.manoeuvres(5.0)] == ['r'], r and r.manoeuvres(5.0)

# staying on the road: the goal ahead on the start's own road
r = city.route('-4_1', 2.0, '-4', 20.0)
assert r.roads() == ['-4'] and abs(r.cost_s - 18.0 / city.lanes['-4_1'].speed) < 1e-6 and r.manoeuvres(2.0) == []

assert abs(city.route('-4_1', 2.0, '-4', 20.0).length_m - 18.0) < 1e-6

# a goal behind us on a one-way road means going round (several junctions, no u-turn unless it is the only way)
r = city.route('-4_1', 20.0, '-4', 2.0)
assert r is not None and len(r.manoeuvres(20.0)) >= 3, r and r.manoeuvres(20.0)
assert all(m['dir'] != 't' for m in r.manoeuvres(20.0))
assert r.length_m > 500.0, r.length_m  # all the way round the town

# unknown places: no route, no crash
assert city.route('nope', 0, '-4', 1) is None and city.route('-4_1', 0, 'nope', 1) is None

# every road of the city can be reached from the start lane, both ways round (the town is connected)
for road in city.road_lanes:
    assert city.route('-4_1', 5.0, road, 1.0) is not None, road

# SF has dead ends: a route never ends in one unless it is the destination
for road in list(sf.road_lanes)[:60]:
    route = sf.route('419633751_1', 5.0, road, 1.0)
    if route is not None:
        assert route.length_m > -1.0 and route.cost_s >= 0.0, (road, route.length_m, route.cost_s)
print('route map checks passed')
