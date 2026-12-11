#!/usr/bin/env python3
"""Measures the generated town (make_town.py) against its own road network. Nothing is judged by eye here: every number is a distance
from a computed position to the road surface or to a lane. Exit code 1 if any check fails.   python3 make_town_check.py"""

import itertools
import math
import re
import sys
import xml.etree.ElementTree as ET

import make_town as T
import signals

failures = []


def check(ok, text):
    print(('ok    ' if ok else 'FAIL  ') + text)
    if not ok:
        failures.append(text)


ctr = T.centres()
HALF = T.HALF


def road_rects():
    """The paved surface as axis-aligned rectangles (x0, y0, x1, y1): the junction squares and every road, stubs included."""
    rects = []
    reach = HALF + T.ARM + T.STUB
    for (i, j), (x, y) in ctr.items():
        rects.append((x - HALF, y - HALF, x + HALF, y + HALF))
        for arm, (dx, dy) in T.ARMS.items():
            inside = 0 <= i + dx < T.GRID and 0 <= j + dy < T.GRID
            length = T.SPACING if inside else reach
            if inside and (dx < 0 or dy < 0):
                continue  # the road between two junctions is added from its lower-left end
            x1, y1 = x + dx * length, y + dy * length
            lo = (min(x, x1), min(y, y1))
            hi = (max(x, x1), max(y, y1))
            rects.append(
                (
                    lo[0] - (HALF if dy else 0),
                    lo[1] - (HALF if dx else 0),
                    hi[0] + (HALF if dy else 0),
                    hi[1] + (HALF if dx else 0),
                )
            )
    return rects


RECTS = road_rects()


def distance_to_road(x, y):
    """0 on the paved surface; else the distance to its nearest edge."""
    best = 1e9
    for x0, y0, x1, y1 in RECTS:
        dx = max(x0 - x, 0, x - x1)
        dy = max(y0 - y, 0, y - y1)
        best = min(best, math.hypot(dx, dy))
    return best


# ---- the network
root = ET.parse(T.NET_DIR / 'sumo.net.xml').getroot()
ox, oy = map(float, root.find('location').get('netOffset').split(','))
lanes = {l.get('id'): l for l in root.iter('lane')}
incoming = {}
for n in root.findall('junction'):
    if n.get('id').startswith('J'):
        incoming[n.get('id')] = [l for l in n.get('incLanes').split()]
ends_ok = True
worst = 0.0
for jid, lane_ids in incoming.items():
    i, j = int(jid[1]), int(jid[2])
    cx, cy = ctr[(i, j)]
    for lid in lane_ids:
        pts = [tuple(map(float, p.split(',')[:2])) for p in lanes[lid].get('shape').split()]
        ex, ey = pts[-1][0] - ox, pts[-1][1] - oy
        d = max(abs(ex - cx), abs(ey - cy))  # the lane ends on the square's edge: its larger offset is the half width
        worst = max(worst, abs(d - HALF))
check(
    len(incoming) == 9 and all(len(v) == 8 for v in incoming.values()),
    'every junction has 4 arms of 2 lanes in (8 incoming lanes), 9 junctions',
)
check(worst < 0.02, f"every incoming lane ends on its junction square's edge (largest deviation {worst:.3f} m)")
tl = {t.get('id') for t in root.findall('tlLogic')}
check(tl == {T.node_id(i, j) for i, j in ctr}, f'all 9 junctions have a signal program ({len(tl)})')

# ---- the world text
text = (T.HERE / 'worlds' / 'rdk_town.wbt').read_text()


def blocks(kind):
    return re.findall(r'^' + kind + r' \{\n(.*?)\n\}\n', text, re.M | re.S)


def field(block, name, n=3):
    m = re.search(r'^\s*' + name + r' ([-\d.e ]+)$', block, re.M)
    return [float(v) for v in m.group(1).split()][:n] if m else None


# ---- signal gantries
gantries = blocks('CrossRoadsTrafficLight')
check(len(gantries) == 9, f'one signal gantry per junction: {len(gantries)} for 9 junctions')
poles = []
for g in gantries:
    tx, ty, _ = field(g, 'translation')
    size = field(g, 'size', 2)[0]
    for sx, sy, rot in T.POLES:
        poles.append((tx + sx * size / 2, ty + sy * size / 2))
check(len(poles) == 36, f'4 poles per gantry, {len(poles)} poles in all')
nearest_pair = min(math.dist(a, b) for a, b in itertools.combinations(poles, 2))
check(nearest_pair > 20.0, f'no two poles close together (nearest pair {nearest_pair:.1f} m): nothing doubled')
off = [distance_to_road(*p) for p in poles]
check(
    min(off) >= 0.5,
    f'every pole stands clear of the paved surface (nearest {min(off):.2f} m from it, farthest {max(off):.2f} m)',
)
check(max(off) <= 3.0, 'and close to it (on the corner, beside the sidewalk), not out in the blocks')

# ---- the heads sit over the lane they serve
gap = []
lane_w = T.LANE_W
for (i, j), centre in ctr.items():
    heads = T.gantry_heads(centre)
    for arm, kinds in heads.items():
        dx, dy = T.ARMS[arm]
        # the arm's approach heads towards the junction: unit travel direction (-dx, -dy); the right-hand side of travel is (dy... ) rotated
        tx, ty = -dx, -dy
        rx, ry = ty, -tx  # right of travel
        for kind, expected_lane in (('straight', 0), ('arrow', 1)):  # lane 0 = the right lane
            hx, hy, hz = kinds[kind]
            across = (hx - centre[0]) * rx + (hy - centre[1]) * ry  # metres to the right of the road's centre line
            lane_from_right = int((HALF - across) // lane_w)  # 0 = the right lane
            ok = lane_from_right == expected_lane
            gap.append((arm, kind, round(across, 2), lane_from_right, ok))
bad = [g for g in gap if not g[4]]
check(
    not bad,
    f'the straight head hangs over the right lane and the arrow over the left lane on all 36 approaches ({len(gap) - len(bad)} of {len(gap)} right; {bad[:3]})',
)
upright_clear = []
for (i, j), centre in ctr.items():
    for arm, kinds in T.gantry_heads(centre).items():
        x, y, _ = kinds['upright']
        upright_clear.append(distance_to_road(x, y))
check(
    min(upright_clear) >= 0.5,
    f"the upright head's pole is off the road everywhere (nearest {min(upright_clear):.2f} m)",
)

# ---- stop lines and crossings: one of each per approach, in the right place
bars = [b for b in blocks('Pose') if 'Box' in b]
check(len(bars) == 36, f'one stop line per approach: {len(bars)} for 36 approaches')
lines = signals.stop_lines(T.NET_DIR / 'sumo.net.xml', T.axis_groups(), T.ARM)
worst_line = 0.0
for jid, edge, x, y, yaw, width in lines:
    i, j = int(jid[1]), int(jid[2])
    cx, cy = ctr[(i, j)]
    dist = max(abs(x - cx), abs(y - cy))  # along the arm
    worst_line = max(worst_line, abs(dist - (HALF + T.ARM)))
    check_on = distance_to_road(x, y) == 0
    if not check_on:
        failures.append(f'stop line {edge} is off the road')
check(
    worst_line < 0.02, f'every stop line is {T.ARM} m before its junction edge (largest deviation {worst_line:.3f} m)'
)
cross = blocks('PedestrianCrossing')
check(len(cross) == 36, f'one pedestrian crossing per approach: {len(cross)}')
bad_cross = []
for c in cross:
    x, y, _ = field(c, 'translation')
    rot = field(c, 'rotation', 4)
    size = field(c, 'size', 2)
    # the crossing's centre lies on the arm's axis, 4 m beyond the junction edge; its long side lies across the road and fits within it
    jx = min(ctr.values(), key=lambda p: math.hypot(p[0] - x, p[1] - y))
    along = max(abs(x - jx[0]), abs(y - jx[1]))
    across = min(abs(x - jx[0]), abs(y - jx[1]))
    if abs(along - (HALF + T.CROSSING_FROM_EDGE)) > 0.01 or across > 0.01 or size[0] > T.ROAD_W:
        bad_cross.append((x, y, along, across, size))
check(
    not bad_cross,
    f'every crossing is centred on its arm, {T.CROSSING_FROM_EDGE} m beyond the junction edge, and no wider than the road {bad_cross[:2]}',
)
band_far = HALF + T.CROSSING_FROM_EDGE + T.CROSSING_BAND / 2
check(
    band_far < HALF + T.ARM - 1.0,
    f'the crossing ends {HALF + T.ARM - band_far:.2f} m before the stop line: a stopped car is not on the zebra',
)

# ---- buildings
corner_gap = []
for b in blocks('SimpleBuilding'):
    tx, ty, _ = field(b, 'translation')
    cs = [float(v) for v in re.search(r'corners \[(.*?)\]', b, re.S).group(1).replace(',', ' ').split()]
    for k in range(0, len(cs), 2):
        corner_gap.append(distance_to_road(tx + cs[k], ty + cs[k + 1]))
check(
    min(corner_gap) >= T.SIDEWALK_W + T.SETBACK - 0.01,
    f'every building corner is at least {T.SIDEWALK_W + T.SETBACK} m from the paved surface (nearest {min(corner_gap):.2f} m)',
)
pole_to_building = []
for b in blocks('SimpleBuilding'):
    tx, ty, _ = field(b, 'translation')
    cs = [float(v) for v in re.search(r'corners \[(.*?)\]', b, re.S).group(1).replace(',', ' ').split()]
    xs, ys = cs[0::2], cs[1::2]
    x0, x1, y0, y1 = tx + min(xs), tx + max(xs), ty + min(ys), ty + max(ys)
    for px, py in poles:
        pole_to_building.append(math.hypot(max(x0 - px, 0, px - x1), max(y0 - py, 0, py - y1)))
check(min(pole_to_building) > 1.5, f'no pole is inside or against a building (nearest {min(pole_to_building):.2f} m)')

# ---- the car's start
m = re.search(r'DEF WEBOTS_VEHICLE0 BmwX5 \{\n  translation ([-\d.]+) ([-\d.]+)', text)
ex, ey = float(m.group(1)), float(m.group(2))
check(distance_to_road(ex, ey) == 0, f'the car starts on the road ({ex:.1f}, {ey:.1f})')

print('\n' + ('ALL CHECKS PASSED' if not failures else f'{len(failures)} CHECK(S) FAILED'))
sys.exit(1 if failures else 0)
