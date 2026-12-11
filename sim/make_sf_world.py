"""Equip worlds/rdk_sf.wbt (San Francisco, SoMa, generated from OpenStreetMap) with the same car as the city: it
replaces everything from the car's node to the end of the file, so it can be run again after any change.

Also writes worlds/sf.json: the lane width at the start and where the test objects stand."""

import json
import math
import os
import pathlib
import xml.etree.ElementTree as ET

import ego_car
import make_map
from road_frame import to_world
from signals import add_signals, junction_groups, signal_posts, stop_line_nodes, stop_lines

WORLDS = pathlib.Path(__file__).resolve().parent / 'worlds'
EGO_CONTROLLER = os.environ.get('EGO_CONTROLLER', 'ros_bridge')
EGO_EDGE, EGO_LANE, EGO_START_M = '617990571', 1, 20.0  # Folsom Street, middle lane, 20 m in
SUMO_RADIUS_M = 150  # traffic is drawn only this close to the viewpoint, which follows the car
PARKED_AT_M, PEDESTRIANS_AT_M = 60.0, (30.0, 32.0)
WEBOTS = 'https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects'
EXTRA_PROTOS = (
    f'{WEBOTS}/humans/pedestrian/protos/Pedestrian.proto',
    f'{WEBOTS}/vehicles/protos/tesla/TeslaModel3Simple.proto',
)
MARKER = 'DEF WEBOTS_VEHICLE0 BmwX5 {'
# the first crossing on the car's route (three roads meet there, 259 m from the start) is signalled like a real one
SIGNALLED = ('65317542',)
SIGNAL_STOP_BACK_M = (
    8.75  # the line is painted this far before the junction (as in the city: the heads are then in view)
)
ROUTE_APPROACH, ROUTE_LANE = '419633751', 1  # the road and lane the test route takes into the crossing
ROUTE_GOAL_ROAD, ROUTE_GOAL_M = '255168047_1', 40.0  # where the test route ends: straight on through the crossing
HEAD_HEIGHT_M = 2.4  # the middle of a head on its post (Webots Pole + TrafficLight)
TRAFFIC_LIGHT_PROTOS = tuple(
    f'{WEBOTS}/objects/traffic/protos/{name}.proto'
    for name in ('Pole', 'TrafficLight', 'TrafficLightStandardLampGeometry')
)


def route_signal_heads(net, groups):
    """The map entry for the route's approach: every signal head at the junction as the car reads it ('ahead,left,height,mine/...'):
    metres past the stop line, left of the lane the route uses, height, and whether the head is for the route's approach (1) or
    another one (0). Measured from the lane's own stop point."""
    root = ET.parse(net).getroot()
    ox, oy = map(float, root.find('location').get('netOffset').split(','))
    lane = next(lane for lane in root.iter('lane') if lane.get('id') == f'{ROUTE_APPROACH}_{ROUTE_LANE}')
    pts = [tuple(map(float, p.split(',')[:2])) for p in lane.get('shape').split()]
    yaw = math.atan2(pts[-1][1] - pts[-2][1], pts[-1][0] - pts[-2][0])
    ux, uy = math.cos(yaw), math.sin(yaw)
    sx, sy = (
        pts[-1][0] - ox - SIGNAL_STOP_BACK_M * ux,
        pts[-1][1] - oy - SIGNAL_STOP_BACK_M * uy,
    )  # the lane's stop point
    heads = []
    for _, edge, x, y, _, _ in signal_posts(net, groups, SIGNAL_STOP_BACK_M):
        mine = 1 if edge == ROUTE_APPROACH else 0
        heads.append(f'{(x - sx) * ux + (y - sy) * uy:.2f},{-(x - sx) * uy + (y - sy) * ux:.2f},{HEAD_HEIGHT_M},{mine}')
    return '/'.join(heads)


def signal_nodes(net, groups):
    """Painted stop lines and two signal heads per approach on the kerb side, each clear of every lane, as world text."""
    lines = stop_lines(net, groups, SIGNAL_STOP_BACK_M)
    text = stop_line_nodes(lines)
    for junction, edge, x, y, yaw, kind in signal_posts(net, groups, SIGNAL_STOP_BACK_M):
        group = 'A' if edge in groups[junction]['A'] else 'B'
        text += (
            f'Robot {{\n  translation {x:.2f} {y:.2f} 0\n  rotation 0 0 1 {yaw + math.pi:.4f}\n'
            f'  name "signal {edge} {kind}"\n  controller "hil_signal_post"\n  controllerArgs ["{group}"]\n'
            '  children [\n    Pole {\n      slot [\n        TrafficLight {\n'
            '          lamp_geometry TrafficLightStandardLampGeometry {\n          }\n        }\n      ]\n    }\n  ]\n}\n'
        )
    return text


class Lane:
    """The centre line of the SUMO lane the car starts in, continued onto the following lanes, in world coordinates."""

    def __init__(self):
        net = ET.parse(WORLDS / 'rdk_sf_net' / 'sumo.net.xml').getroot()
        ox, oy = map(float, net.find('location').get('netOffset').split(','))
        lane = next(
            lane
            for edge in net.findall('edge')
            if edge.get('id') == EGO_EDGE
            for lane in edge.findall('lane')
            if lane.get('index') == str(EGO_LANE)
        )
        self.width = float(lane.get('width', 3.2))
        points = (p.split(',') for p in lane.get('shape').split())
        self.points = [(float(p[0]) - ox, float(p[1]) - oy) for p in points]

    def at(self, ahead, left=0.0):
        """-> (x, y, yaw) `ahead` metres along the lane from the car's start and `left` metres off its centre."""
        to_go = EGO_START_M + ahead
        for k, ((x0, y0), (x1, y1)) in enumerate(zip(self.points, self.points[1:])):
            length = math.hypot(x1 - x0, y1 - y0)
            if to_go <= length or k == len(self.points) - 2:  # the last piece is carried straight on
                yaw = math.atan2(y1 - y0, x1 - x0)
                x, y = to_world((x0, y0, yaw), to_go, left)
                return x, y, yaw
            to_go -= length
        raise ValueError('the lane has no shape')


def pedestrian(def_name, name, lane, ahead, d_from, d_to, speed, extra=''):
    (ax, ay), (bx, by) = lane.at(ahead, d_from)[:2], lane.at(ahead, d_to)[:2]
    return f"""DEF {def_name} Pedestrian {{
  translation {ax:.2f} {ay:.2f} 1.27
  name "{name}"
  controllerArgs ["--trajectory={ax:.2f} {ay:.2f}, {bx:.2f} {by:.2f}", "--speed={speed}"]
{extra}}}
"""


def main():
    lane = Lane()
    x, y, yaw = lane.at(0.0)
    path = WORLDS / 'rdk_sf.wbt'
    world = path.read_text()
    world = world[: world.index(MARKER)]
    for url in EXTRA_PROTOS + TRAFFIC_LIGHT_PROTOS:
        if f'\nEXTERNPROTO "{url}"' not in world:
            world = world.replace('\nWorldInfo {', f'\nEXTERNPROTO "{url}"\nWorldInfo {{', 1)
    parked_x, parked_y, parked_yaw = lane.at(PARKED_AT_M)
    world += ego_car.node(x, y, yaw, EGO_CONTROLLER)
    world += f"""DEF WEBOTS_VEHICLE1 TeslaModel3Simple {{
  translation {parked_x:.2f} {parked_y:.2f} 0.4
  rotation 0 0 1 {parked_yaw:.4f}
  name "lane_changer"
}}
Robot {{
  name "scenario"
  controller "lane_change_actor"
  supervisor TRUE
}}
SumoInterface {{
  laneChangeDelay 0
  gui FALSE
  radius {SUMO_RADIUS_M}
}}
"""
    world += pedestrian('HIL_PED_A', 'pedestrian_a', lane, PEDESTRIANS_AT_M[0], 8.0, -8.0, 1.2)
    world += pedestrian(
        'HIL_PED_B', 'pedestrian_b', lane, PEDESTRIANS_AT_M[1], -8.0, 8.0, 1.0, '  shirtColor 0.8 0.2 0.2\n'
    )
    net = WORLDS / 'rdk_sf_net' / 'sumo.net.xml'
    groups = {junction: junction_groups(net, junction) for junction in SIGNALLED}
    add_signals(net, groups, SIGNAL_STOP_BACK_M)  # SUMO's cars obey the same timetable
    world += signal_nodes(net, groups)
    signal_heads = route_signal_heads(net, groups)
    path.write_text(world)
    config = {
        'comment': 'Written by make_sf_world.py. The car itself reads only lane_width_m (a map value).',
        'lane_width_m': lane.width,
        'route_from': f'{ROUTE_APPROACH}_{ROUTE_LANE},0.0',  # the route the car is given on the map (config/maps/sf_map.json)
        'route_to': f'{ROUTE_GOAL_ROAD},{ROUTE_GOAL_M}',
        'stop_back_m': SIGNAL_STOP_BACK_M,  # where the crossing's stop line is painted: metres before the lane's end
        'signal_heads': signal_heads,  # the map entry for the route's signalled approach (src/signal_map.py)
        'car_env': {'HIL_PARK_AT': f'{parked_x:.2f},{parked_y:.2f},{parked_yaw:.4f}'},
        'empty_env': {'HIL_END_AFTER_M': '150'},
    }
    (WORLDS / 'sf.json').write_text(json.dumps(config, indent=2) + '\n')
    (WORLDS.parent.parent / 'config' / 'maps' / 'sf_map.json').write_text(
        json.dumps(make_map.export(net, 'sf'), separators=(',', ':'))
    )
    print(f'wrote {path.name}: car at ({x:.1f}, {y:.1f}) heading {math.degrees(yaw):.1f} deg, lane {lane.width} m')


if __name__ == '__main__':
    main()
