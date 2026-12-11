#!/usr/bin/env python3
"""Parallax Town: a clean generated town, built from ONE road network (a SUMO net) so that the world, the car's map and the traffic agree.

    python3 make_town.py            writes worlds/rdk_town.wbt, worlds/rdk_town_net/, ../config/maps/town_map.json, worlds/town.json

Dimensions are the Webots city's own (roads 21.5 m wide, 2 lanes of 5.375 m each way, intersections with 8.75 m arms, the signal gantry
CrossRoadsTrafficLight with `size` = road width - 0.7), so every piece is used the way Webots' city world uses it. Everything placed in the
world is computed from the network or from the pieces' own definitions, never typed in by eye; make_town_check.py measures it.

Layout (x east, y north, metres): GRID x GRID junctions, SPACING apart; the outer arms are stubs ending in a dead end."""

import json
import xml.etree.ElementTree as ET
import math
import pathlib
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'controllers' / 'hil_signals'))

GRID = 3  # junctions per side
ROAD_W = 21.5  # total width of a road (2 + 2 lanes)
LANES_PER_WAY = 2
LANE_W = ROAD_W / (2 * LANES_PER_WAY)  # 5.375
HALF = ROAD_W / 2  # the junction square reaches this far from its centre
ARM = 8.75  # the intersection piece's arms: where the stop line is painted (from the junction's edge)
SEGMENT = 40.0  # a straight road between two arms
SPACING = ROAD_W + 2 * ARM + SEGMENT  # junction centre to junction centre: 79 m
STUB = 40.0  # an outer arm: road beyond its arm
SPEED_MS = 50 / 3.6
NET_DIR = HERE / 'worlds' / 'rdk_town_net'


def centres():
    """The junction centres: {(i, j): (x, y)}, the grid centred on the origin."""
    mid = (GRID - 1) / 2
    return {(i, j): ((i - mid) * SPACING, (j - mid) * SPACING) for i in range(GRID) for j in range(GRID)}


def node_id(i, j):
    return f'J{i}{j}'


def write_net_sources():
    """Node and edge files of the grid; -> list of file names. Edge ids: <from>_<to>."""
    NET_DIR.mkdir(parents=True, exist_ok=True)
    nodes, edges = [], []
    reach = HALF + ARM + STUB  # centre of an outer junction to the end of its stub
    for (i, j), (x, y) in centres().items():
        shape = ' '.join(
            f'{x + sx:.2f},{y + sy:.2f}' for sx, sy in ((-HALF, -HALF), (HALF, -HALF), (HALF, HALF), (-HALF, HALF))
        )
        nodes.append(f'<node id="{node_id(i, j)}" x="{x:.2f}" y="{y:.2f}" type="traffic_light" shape="{shape}"/>')
    ends = {}
    for (i, j), (x, y) in centres().items():
        for name, (dx, dy), outside in (
            ('W', (-1, 0), i == 0),
            ('E', (1, 0), i == GRID - 1),
            ('S', (0, -1), j == 0),
            ('N', (0, 1), j == GRID - 1),
        ):
            if outside:
                end = f'END_{node_id(i, j)}_{name}'
                ends[end] = (x + dx * reach, y + dy * reach)
                nodes.append(f'<node id="{end}" x="{ends[end][0]:.2f}" y="{ends[end][1]:.2f}" type="dead_end"/>')
                edges.append((node_id(i, j), end))
                edges.append((end, node_id(i, j)))
    for i, j in centres():
        for di, dj in ((1, 0), (0, 1)):
            if i + di < GRID and j + dj < GRID:
                edges.append((node_id(i, j), node_id(i + di, j + dj)))
                edges.append((node_id(i + di, j + dj), node_id(i, j)))
    edge_xml = [
        f'<edge id="{a}_{b}" from="{a}" to="{b}" numLanes="{LANES_PER_WAY}" speed="{SPEED_MS:.3f}" width="{LANE_W}"/>'
        for a, b in edges
    ]
    (NET_DIR / 'town.nod.xml').write_text('<nodes>\n  ' + '\n  '.join(nodes) + '\n</nodes>\n')
    (NET_DIR / 'town.edg.xml').write_text('<edges>\n  ' + '\n  '.join(edge_xml) + '\n</edges>\n')
    return ends


def build_net():
    """netconvert the sources into sumo.net.xml."""
    subprocess.run(
        [
            'netconvert',
            '--node-files',
            str(NET_DIR / 'town.nod.xml'),
            '--edge-files',
            str(NET_DIR / 'town.edg.xml'),
            '--output-file',
            str(NET_DIR / 'sumo.net.xml'),
            '--no-turnarounds',
            'true',
            '--junctions.corner-detail',
            '5',
            '--default.lanewidth',
            str(LANE_W),
            '--no-warnings',
            'true',
        ],
        check=True,
    )


# ---------------------------------------------------------------------------------------------------------------------
# signals
# ---------------------------------------------------------------------------------------------------------------------
GANTRY_SIZE = (
    ROAD_W + 3.0
)  # poles 1.5 m outside the paved square (Webots' city puts them on its corner: a car turning right passes 1.0 m from it)
POLES = (  # CrossRoadsTrafficLight's four poles: (sign x, sign y, rotation about z); each serves the arm it faces
    (-1, -1, 3.14156),  # pole 1: serves the west arm (traffic heading east)
    (1, -1, -1.5708),  # pole 2: the south arm (heading north)
    (1, 1, 0.0),  # pole 3: the east arm (heading west)
    (-1, 1, 1.5708),  # pole 4: the north arm (heading south)
)
HEADS = {
    'upright': (0.04, 0.025, 1.8),
    'straight': (0.04, -3.1, 4.4),
    'arrow': (0.04, -8.1, 4.4),
}  # in a pole's frame (TrafficLightBigPole)
FACING = {0: 'W', 1: 'S', 2: 'E', 3: 'N'}  # the arm a pole serves


def gantry_heads(centre):
    """-> {arm: {head kind: (x, y, z)}} in world coordinates, from the proto's own numbers (pole positions and the heads' offsets)."""
    cx, cy = centre
    out = {}
    for k, (sx, sy, rot) in enumerate(POLES):
        px, py = cx + sx * GANTRY_SIZE / 2, cy + sy * GANTRY_SIZE / 2
        c, s_ = math.cos(rot), math.sin(rot)
        out[FACING[k]] = {
            kind: (px + c * lx - s_ * ly, py + s_ * lx + c * ly, lz) for kind, (lx, ly, lz) in HEADS.items()
        }
    return out


def axis_groups():
    """{junction id: {'A': incoming edges along x, 'B': along y}}: group A is the one the gantry's poles 1 and 3 show."""
    import xml.etree.ElementTree as ET

    root = ET.parse(NET_DIR / 'sumo.net.xml').getroot()
    lanes = {lane.get('id'): lane for lane in root.iter('lane')}
    groups = {}
    for i, j in centres():
        junction = next(n for n in root.findall('junction') if n.get('id') == node_id(i, j))
        along_x, along_y = [], []
        for lane_id in junction.get('incLanes').split():
            edge = lane_id.rsplit('_', 1)[0]
            pts = [tuple(map(float, p.split(',')[:2])) for p in lanes[lane_id].get('shape').split()]
            heading = math.atan2(pts[-1][1] - pts[-2][1], pts[-1][0] - pts[-2][0])
            target = along_x if abs(math.cos(heading)) > 0.7 else along_y
            if edge not in target:
                target.append(edge)
        groups[node_id(i, j)] = {'A': tuple(sorted(along_x)), 'B': tuple(sorted(along_y))}
    return groups


# ---------------------------------------------------------------------------------------------------------------------
# the world
# ---------------------------------------------------------------------------------------------------------------------
SIDEWALK_W = 0.8  # Webots' road border width
SETBACK = 4.0  # a building stands this far behind the sidewalk
ASPHALT_Z = 0.02  # the road pieces' height, as in the city world
CROSSING_FROM_EDGE = 4.0  # the zebra's middle: between the junction's edge and the stop line (8.75)
CROSSING_BAND = 3.0
HEAD_NOTE = "the gantry heads and everything else placed here is computed from the network or from Webots' own pieces"

ARMS = {'W': (-1, 0), 'E': (1, 0), 'S': (0, -1), 'N': (0, 1)}


def straight_road(x, y, yaw, length, name):
    rot = f'  rotation 0 0 1 {yaw:.6f}\n' if yaw else ''
    return (
        f'StraightRoadSegment {{\n  translation {x:.3f} {y:.3f} {ASPHALT_Z}\n{rot}  name "{name}"\n  width {ROAD_W}\n  numberOfLanes 4\n'
        f'  numberOfForwardLanes 2\n  lines [\n    RoadLine {{\n    }}\n    RoadLine {{\n      color 0.85 0.75 0.3\n      type "double"\n    }}\n  ]\n'
        f'  rightBarrier FALSE\n  leftBarrier FALSE\n  length {length}\n}}\n'
    )


def roads_text():
    text, ctr = '', centres()
    for (i, j), (x, y) in ctr.items():
        for di, dj, yaw in ((1, 0, 0.0), (0, 1, math.pi / 2)):  # the road to the east / north neighbour
            if i + di < GRID and j + dj < GRID:
                sx = x + di * (HALF + ARM)
                sy = y + dj * (HALF + ARM)
                text += straight_road(sx, sy, yaw, SEGMENT, f'road {node_id(i, j)}-{node_id(i + di, j + dj)}')
        for arm, (dx, dy) in ARMS.items():  # outer stubs
            ni, nj = i + dx, j + dy
            if not (0 <= ni < GRID and 0 <= nj < GRID):
                sx, sy = x + dx * (HALF + ARM), y + dy * (HALF + ARM)
                yaw = {'E': 0.0, 'W': math.pi, 'N': math.pi / 2, 'S': -math.pi / 2}[arm]
                text += straight_road(sx, sy, yaw, STUB, f'stub {node_id(i, j)}-{arm}')
    return text


def intersections_text():
    text = ''
    for (i, j), (x, y) in centres().items():
        text += (
            f'RoadIntersection {{\n  translation {x:.3f} {y:.3f} {ASPHALT_Z}\n  rotation 0 0 1 0.785398\n  name "junction {node_id(i, j)}"\n'
            f'  roadsWidth {ROAD_W}\n  startRoadsLength [\n    {ARM}\n  ]\n  startRoadsNumberOfLanes 4\n  startRoadsStartLine []\n'
            f'  startRoadsLine [\n    RoadLine {{\n    }}\n    RoadLine {{\n      color 0.85 0.75 0.3\n      type "double"\n    }}\n  ]\n}}\n'
        )
        text += (
            f'CrossRoadsTrafficLight {{\n  controller "hil_signals"\n  translation {x:.3f} {y:.3f} 0\n  name "signals {node_id(i, j)}"\n'
            f'  size {GANTRY_SIZE} {GANTRY_SIZE}\n}}\n'
        )
    return text


ZEBRA_ARM = (
    0,
    1,
    'E',
)  # the crossing on the east arm of J01 (row 0, column 1): the car coming out of J01 east meets it 4 m past the junction's edge
ZEBRA_KERB_M = HALF + 0.6  # the person waits this far from the crossing's middle, just off the road


def zebra_ped_text():
    """A person who waits at the kerb beside the J01 east crossing and, with HIL_ZEBRA set (pedestrian controller), crosses it once when the
    car comes near. Without HIL_ZEBRA the controller leaves it where it is, under the ground."""
    (cx, cy), (dx, dy) = centres()[ZEBRA_ARM[:2]], ARMS[ZEBRA_ARM[2]]
    zx, zy = cx + dx * (HALF + CROSSING_FROM_EDGE), cy + dy * (HALF + CROSSING_FROM_EDGE)
    # the crossing's long side lies across the road: the person walks along it, from the south kerb to the north one
    ax, ay, bx, by = (
        (zx, zy - ZEBRA_KERB_M, zx, zy + ZEBRA_KERB_M) if dx else (zx - ZEBRA_KERB_M, zy, zx + ZEBRA_KERB_M, zy)
    )
    return (
        f'DEF HIL_PED_ZEBRA Pedestrian {{\n  translation {ax:.3f} {ay:.3f} -10\n  name "zebra_ped"\n'
        f'  controllerArgs ["--trajectory={ax:.3f} {ay:.3f}, {bx:.3f} {by:.3f}", "--speed=1.2"]\n  shirtColor 0.2 0.5 0.8\n}}\n'
    )


def crossings_text():
    text = ''
    for (i, j), (x, y) in centres().items():
        for arm, (dx, dy) in ARMS.items():
            d = HALF + CROSSING_FROM_EDGE
            cx, cy = x + dx * d, y + dy * d
            rot = 0.0 if dx == 0 else math.pi / 2  # the long side lies across the road
            r = f'  rotation 0 0 1 {rot:.6f}\n' if rot else ''
            text += f'PedestrianCrossing {{\n  translation {cx:.3f} {cy:.3f} -0.06\n{r}  name "crossing {node_id(i, j)}-{arm}"\n  size {ROAD_W - 0.5} {CROSSING_BAND}\n  enableBoundingObject FALSE\n}}\n'
    return text


BUILDING_STYLES = (
    'classic building',
    'glass building',
    'orange building',
    'gray glass building',
    'blue glass building',
)


def buildings_text():
    """One building per city block (between four junctions), its footprint inside the block with a setback behind the sidewalks."""
    text, ctr, k = '', centres(), 0
    margin = HALF + SIDEWALK_W + SETBACK
    for i in range(GRID - 1):
        for j in range(GRID - 1):
            (x0, y0), (x1, y1) = ctr[(i, j)], ctr[(i + 1, j + 1)]
            lo = (x0 + margin, y0 + margin)
            hi = (x1 - margin, y1 - margin)
            floors = 4 + (3 * k) % 9
            style = BUILDING_STYLES[k % len(BUILDING_STYLES)]
            corners = ', '.join(
                f'{x - lo[0]:.2f} {y - lo[1]:.2f}'
                for x, y in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]))
            )
            text += (
                f'SimpleBuilding {{\n  translation {lo[0]:.3f} {lo[1]:.3f} 0\n  name "block {i}{j}"\n  floorNumber {floors}\n  floorHeight 3.4\n'
                f'  corners [{corners}]\n  wallType "{style}"\n  roofShape "flat roof"\n}}\n'
            )
            k += 1
    return text


def world_text(ego_pose, with_ego=True):
    import ego_car
    import signals

    city = (HERE / 'worlds' / 'rdk_city.wbt').read_text()
    head = city[: city.index('\nCurvedRoadSegment {') + 1]
    head = head.replace(
        '\n\n',
        '\n\nEXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/buildings/protos/SimpleBuilding.proto"\n',
        1,
    )
    groups = axis_groups()
    lines = signals.stop_lines(NET_DIR / 'sumo.net.xml', groups, ARM)
    text = (
        head
        + roads_text()
        + intersections_text()
        + signals.stop_line_nodes(lines)
        + crossings_text()
        + zebra_ped_text()
        + buildings_text()
    )
    if with_ego:
        text += ego_car.node(*ego_pose, 'ros_bridge')
    text += (  # the emergency-braking test's obstacle: parked under the ground until sudden_obstacle puts it in the car's lane (HIL_OBSTACLE)
        'DEF OBSTACLE Solid {\n  translation 0 0 -5\n  children [\n    Shape {\n      appearance PBRAppearance {\n        baseColor 0.9 0.3 0.1\n        metalness 0\n      }\n'
        '      geometry Box {\n        size 0.5 0.5 1.7\n      }\n    }\n  ]\n  name "obstacle"\n  boundingObject Box {\n    size 0.5 0.5 1.7\n  }\n}\n'
        'Robot {\n  name "obstacle actor"\n  controller "sudden_obstacle"\n  supervisor TRUE\n}\n'
    )
    text += 'SumoInterface {\n  gui FALSE\n}\n'
    return text


def write_sumo_config():
    (NET_DIR / 'sumo.sumocfg').write_text(
        '<configuration>\n  <input>\n    <net-file value="sumo.net.xml"/>\n    <route-files value="sumo.rou.xml"/>\n  </input>\n'
        '  <time>\n    <begin value="0"/>\n  </time>\n  <report>\n    <verbose value="true"/>\n    <no-step-log value="true"/>\n  </report>\n</configuration>\n'
    )
    routes = []
    last = GRID - 1
    for j in range(GRID):  # along each row, both ways; along each column, both ways
        east = (
            [f'END_{node_id(0, j)}_W_{node_id(0, j)}']
            + [f'{node_id(i, j)}_{node_id(i + 1, j)}' for i in range(last)]
            + [f'{node_id(last, j)}_END_{node_id(last, j)}_E']
        )
        west = (
            [f'END_{node_id(last, j)}_E_{node_id(last, j)}']
            + [f'{node_id(i + 1, j)}_{node_id(i, j)}' for i in reversed(range(last))]
            + [f'{node_id(0, j)}_END_{node_id(0, j)}_W']
        )
        routes += [(f'row{j}_east', east), (f'row{j}_west', west)]
    for i in range(GRID):
        north = (
            [f'END_{node_id(i, 0)}_S_{node_id(i, 0)}']
            + [f'{node_id(i, j)}_{node_id(i, j + 1)}' for j in range(last)]
            + [f'{node_id(i, last)}_END_{node_id(i, last)}_N']
        )
        south = (
            [f'END_{node_id(i, last)}_N_{node_id(i, last)}']
            + [f'{node_id(i, j + 1)}_{node_id(i, j)}' for j in reversed(range(last))]
            + [f'{node_id(i, 0)}_END_{node_id(i, 0)}_S']
        )
        routes += [(f'col{i}_north', north), (f'col{i}_south', south)]
    # SUMO's cars do not know the ego car (the Webots bridge only copies them into the world): they keep their lane, as they would
    # have no reason to leave it on these straight roads, instead of changing into it
    xml = '<routes>\n  <vType id="town" lcStrategy="0" lcSpeedGain="0" lcKeepRight="0" lcCooperative="0"/>\n'
    xml += ''.join(f'  <route id="{rid}" edges="{" ".join(edges)}"/>\n' for rid, edges in routes)
    xml += ''.join(
        f'  <flow id="f_{rid}" route="{rid}" type="town" begin="{3 * k}" end="3600" period="30" departLane="random" departSpeed="max"/>\n'
        for k, (rid, _) in enumerate(routes)
    )
    (NET_DIR / 'sumo.rou.xml').write_text(xml + '</routes>\n')


APPROACH_ARM = {(1, 0): 'W', (0, 1): 'S', (-1, 0): 'E', (0, -1): 'N'}  # a car heading this way comes from that arm
HEAD_ORDER = ('upright', 'straight', 'arrow')


def lane_heads(net):
    """{lane id: {'heads_s': text, 'heads_l': text}}: for every lane into a junction, the junction's 12 signal heads as the car reads
    them from the lane's own stop point ('ahead,left,height,mine/...', signal_map.py). Heads_s: mine = this arm's upright and
    straight heads (straight on, right turn); heads_l: mine = this arm's arrow head (left turn). Positions come from gantry_heads()."""
    root = ET.parse(net).getroot()
    ox, oy = map(float, root.find('location').get('netOffset').split(','))
    out = {}
    for (i, j), centre in centres().items():
        heads = gantry_heads(centre)
        junction = next(n for n in root.findall('junction') if n.get('id') == node_id(i, j))
        for lane_id in junction.get('incLanes').split():
            lane = next(l for l in root.iter('lane') if l.get('id') == lane_id)
            pts = [tuple(map(float, p.split(',')[:2])) for p in lane.get('shape').split()]
            yaw = math.atan2(pts[-1][1] - pts[-2][1], pts[-1][0] - pts[-2][0])
            ux, uy = math.cos(yaw), math.sin(yaw)
            sx, sy = pts[-1][0] - ox - ARM * ux, pts[-1][1] - oy - ARM * uy  # the stop point
            arm = APPROACH_ARM[(round(ux), round(uy))]
            text = {'s': [], 'l': []}
            for a, kinds in heads.items():
                for kind in HEAD_ORDER:
                    x, y, z = kinds[kind]
                    where = f'{(x - sx) * ux + (y - sy) * uy:.2f},{-(x - sx) * uy + (y - sy) * ux:.2f},{z}'
                    text['s'].append(f'{where},{int(a == arm and kind != "arrow")}')
                    text['l'].append(f'{where},{int(a == arm and kind == "arrow")}')
            out[lane_id] = {'heads_s': '/'.join(text['s']), 'heads_l': '/'.join(text['l'])}
    return out


def main():
    import make_map
    import signals

    write_net_sources()
    build_net()
    groups = axis_groups()
    signals.add_signals(NET_DIR / 'sumo.net.xml', groups, ARM)  # SUMO's cars obey the same timetable as the lamps
    write_sumo_config()
    # the car starts on the west stub of the middle row, in its right lane, heading east
    reach = HALF + ARM + STUB
    ego = (-(GRID - 1) / 2 * SPACING - reach + 12.0, 0.0 - LANE_W * 1.5, 0.0)
    out = HERE / 'worlds' / 'rdk_town.wbt'
    out.write_text(world_text(ego))
    map_path = HERE.parent / 'config' / 'maps' / 'town_map.json'
    map_path.write_text(
        json.dumps(
            make_map.export(
                NET_DIR / 'sumo.net.xml', 'town', lane_heads(NET_DIR / 'sumo.net.xml'), turns_into_either_lane=True
            ),
            separators=(',', ':'),
        )
    )
    (HERE / 'worlds' / 'town.json').write_text(
        json.dumps(
            {
                'comment': 'Written by make_town.py. The car itself reads only lane_width_m (a map value); the signal heads come from the map.',
                'lane_width_m': round(LANE_W, 2),
                'route_from': f'END_{node_id(0, 1)}_W_{node_id(0, 1)}_0,12.0',  # the middle row, west to east, right lane
                'route_to': f'{node_id(GRID - 1, 1)}_END_{node_id(GRID - 1, 1)}_E,20.0',
                'stop_back_m': ARM,
                'car_env': {},
                'empty_env': {'HIL_END_AFTER_M': '110'},
            },
            indent=2,
        )
        + '\n'
    )
    print('wrote', out, '|', map_path)


if __name__ == '__main__':
    main()
