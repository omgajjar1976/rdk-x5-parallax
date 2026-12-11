"""City signals: every junction on the car's route has them for SUMO's traffic and has a painted stop line set back from
the junction, on the incoming side, from where the lamps are in view. python3 tests/test_sim_signals.py"""

import math
import os
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'sim'))
import signals  # noqa: E402

source = os.path.join(ROOT, 'sim', 'worlds', 'rdk_city_net', 'sumo.net.xml')
with tempfile.TemporaryDirectory() as tmp:
    net = os.path.join(tmp, 'sumo.net.xml')
    shutil.copy(source, net)
    signals.add_signals(net)
    signals.add_signals(net)  # safe to run twice
    root = ET.parse(net).getroot()
    for junction, groups in signals.JUNCTIONS.items():
        assert next(j for j in root.findall('junction') if j.get('id') == junction).get('type') == 'traffic_light'
        logic = [t for t in root.findall('tlLogic') if t.get('id') == junction]
        assert len(logic) == 1, (junction, len(logic))
        links = sorted(
            (c for c in root.findall('connection') if c.get('tl') == junction), key=lambda c: int(c.get('linkIndex'))
        )
        assert {c.get('from') for c in links} == set(groups['A'] + groups['B']), junction
        for phase in logic[0].findall('phase'):  # the two roads are never open together
            open_groups = {
                g
                for c, s in zip(links, phase.get('state'))
                for g, edges in groups.items()
                if s != 'r' and c.get('from') in edges
            }
            assert len(open_groups) <= 1, (junction, phase.attrib)
    assert set(signals.JUNCTIONS) == {'16', '17'}
    for junction, groups in signals.JUNCTIONS.items():  # the automatic grouping finds the same two roads
        found = signals.junction_groups(net, junction)
        assert {frozenset(found['A']), frozenset(found['B'])} == {frozenset(groups['A']), frozenset(groups['B'])}, (
            junction,
            found,
        )

    lines = {(junction, edge): (x, y, yaw) for junction, edge, x, y, yaw, width in signals.stop_lines(net)}
    assert len(lines) == 8, lines
    # the car's two approaches: northbound into 16, then westbound into 17
    x, y, yaw = lines['16', '-4']
    assert abs(y - (-64.55)) < 0.3 and 45 < x < 55 and abs(yaw - math.pi / 2) < 0.1, (x, y, yaw)
    x, y, yaw = lines['17', '-7']
    assert abs(x - (-25.45)) < 0.3 and 45 < y < 55 and abs(abs(yaw) - math.pi) < 0.1, (x, y, yaw)
# San Francisco: three roads meet at 65317542; the two along the car's road go together, the cross street apart
sf = os.path.join(ROOT, 'sim', 'worlds', 'rdk_sf_net', 'sumo.net.xml')
found = signals.junction_groups(sf, '65317542')
assert sorted(map(sorted, found.values())) in (
    [['1575641871', '419633751'], ['397145254']],
    [['397145254'], ['1575641871', '419633751']],
), found
x, y, yaw, width = [row[2:] for row in signals.stop_lines(sf, {'65317542': found}, 8.75) if row[1] == '419633751'][0]
assert abs(width - 7.0) < 0.01, width  # two lanes of 3.5 m
# the posts of the San Francisco crossing stand beside the road, not on a lane (the far ones once stood in the junction)
posts = signals.signal_posts(sf, {'65317542': found}, 8.75)
assert len(posts) == 3, posts  # one post for each of the three approaches
for junction, edge, x, y, yaw, kind in posts:
    distance, half = signals.road_distance(sf, x, y)
    assert distance > half + 0.25, (edge, kind, round(distance, 2), half)
assert {kind for *_, kind in posts} == {'near'} and len({edge for _, edge, *_ in posts}) == 3
print('sim signal checks passed')
