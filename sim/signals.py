"""Give SUMO real signals at the junctions on the car's route (same timetable as the lamps; its cars ignored the Webots
lamps before), and say where their stop lines are painted.

The net file is edited directly. netconvert would add the signals too, but it also rebuilt every lane's geometry."""

import math
import os
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'controllers', 'hil_signals'))
from signal_plan import JUNCTIONS, phases  # noqa: E402

# the painted line cars wait behind: 8.75 m before the lane's end (the Webots junction piece's approach arm). From there
# the near-side lamps are in view; at the lane's end they hang above the car, out of the camera's picture.
STOP_BACK_M = 8.75


def add_signals(net, junctions=None, stop_back_m=STOP_BACK_M):
    """net: path of a sumo.net.xml, rewritten in place (safe to run twice).
    junctions: {junction id: {'A': incoming edges, 'B': ...}}, the city's by default. -> number of signalled movements."""
    tree = ET.parse(net)
    root = tree.getroot()
    total = sum(_signalise(root, j, g, stop_back_m) for j, g in (junctions or JUNCTIONS).items())
    tree.write(net, encoding='UTF-8', xml_declaration=True)
    return total


def junction_groups(net, junction_id):
    """-> {'A': edges, 'B': edges}: the roads into a junction, sorted by the axis they run along (roads within 45 degrees
    of the first one, and their opposites, go together)."""
    root = ET.parse(net).getroot()
    junction = next(j for j in root.findall('junction') if j.get('id') == junction_id)
    lanes = {lane.get('id'): lane for lane in root.iter('lane')}
    heading = {}
    for lane_id in junction.get('incLanes').split():
        points = [tuple(map(float, p.split(',')[:2])) for p in lanes[lane_id].get('shape').split()]
        heading.setdefault(
            lane_id.rsplit('_', 1)[0], math.atan2(points[-1][1] - points[-2][1], points[-1][0] - points[-2][0])
        )
    edges = sorted(heading)
    first = heading[edges[0]]
    groups = {'A': [], 'B': []}
    for edge in edges:
        along = abs(math.cos(heading[edge] - first)) >= math.cos(math.radians(45))
        groups['A' if along else 'B'].append(edge)
    return {group: tuple(members) for group, members in groups.items()}


def _signalise(root, junction_id, groups, stop_back_m):
    junction = next(j for j in root.findall('junction') if j.get('id') == junction_id)
    into = {lane.rsplit('_', 1)[0] for lane in junction.get('incLanes').split()}
    links = [c for c in root.findall('connection') if c.get('from') in into]
    for old in root.findall('tlLogic'):
        if old.get('id') == junction_id:
            root.remove(old)
    logic = ET.Element('tlLogic', id=junction_id, type='static', programID='0', offset='0')
    for seconds, group, kind, colour in phases():
        chars = ''
        for c in links:
            direction = c.get('dir')
            mine = c.get('from') in groups[group] and (
                direction in ('s', 'r') if kind == 'straight' else direction in ('l', 't')
            )
            chars += (
                'r' if not mine or colour == 'red' else 'y' if colour == 'amber' else 'g' if direction == 'r' else 'G'
            )
        ET.SubElement(logic, 'phase', duration=str(seconds), state=chars)
    for i, c in enumerate(links):
        c.set('tl', junction_id)
        c.set('linkIndex', str(i))
        c.set('state', 'o')
    junction.set('type', 'traffic_light')
    for lane in root.iter('lane'):
        if lane.get('id').rsplit('_', 1)[0] in into:
            for old in lane.findall('stopOffset'):
                lane.remove(old)
            ET.SubElement(lane, 'stopOffset', value=str(stop_back_m), vClasses='all')
    root.insert(list(root).index(root.find('junction')), logic)  # SUMO wants programs before the junctions
    return len(links)


def stop_lines(net, junctions=None, back_m=STOP_BACK_M):
    """-> [(junction id, edge, x, y, yaw, width)] in world coordinates: the middle of each approach (all its lanes), back_m
    before the junction; yaw is the direction of travel, width the lanes' together."""
    root = ET.parse(net).getroot()
    ox, oy = map(float, root.find('location').get('netOffset').split(','))
    lanes = {lane.get('id'): lane for lane in root.iter('lane')}
    out = []
    for junction_id in junctions or JUNCTIONS:
        junction = next(j for j in root.findall('junction') if j.get('id') == junction_id)
        approaches = {}
        for lane_id in junction.get('incLanes').split():
            approaches.setdefault(lane_id.rsplit('_', 1)[0], []).append(lanes[lane_id])
        for edge, edge_lanes in approaches.items():
            shapes = [[tuple(map(float, p.split(',')[:2])) for p in lane.get('shape').split()] for lane in edge_lanes]
            (ax, ay), (bx, by) = shapes[0][-2], shapes[0][-1]
            yaw = math.atan2(by - ay, bx - ax)
            ends = [shape[-1] for shape in shapes]
            mx, my = sum(e[0] for e in ends) / len(ends) - ox, sum(e[1] for e in ends) / len(ends) - oy
            width = sum(float(lane.get('width', 3.2)) for lane in edge_lanes)
            out.append((junction_id, edge, mx - back_m * math.cos(yaw), my - back_m * math.sin(yaw), yaw, width))
    return out


def stop_line_nodes(lines):
    """The painted stop lines (stop_lines() rows) as Webots world text: white paint across all lanes of each approach."""
    text = ''
    for _, _, x, y, yaw, width in lines:
        text += (
            f'Pose {{\n  translation {x:.2f} {y:.2f} 0.026\n  rotation 0 0 1 {yaw:.4f}\n  children [\n    Shape {{\n'
            f'      appearance PBRAppearance {{\n        baseColor 0.9 0.9 0.9\n        roughness 1\n        metalness 0\n      }}\n'
            f'      castShadows FALSE\n      geometry Box {{\n        size 0.35 {width - 0.45:.2f} 0.004\n      }}\n    }}\n  ]\n}}\n'
        )
    return text


def road_distance(net, x, y):
    """-> (distance from (x, y) to the nearest lane centre line of the net, that lane's half width), in world coordinates.
    Includes the lanes inside junctions."""
    root = ET.parse(net).getroot()
    ox, oy = map(float, root.find('location').get('netOffset').split(','))
    best = (1e9, 0.0)
    for lane in root.iter('lane'):
        pts = [tuple(map(float, p.split(',')[:2])) for p in lane.get('shape').split()]
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            ax, ay, bx, by = ax - ox, ay - oy, bx - ox, by - oy
            along = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2 or 1.0)
            along = max(0.0, min(1.0, along))
            d = math.hypot(x - ax - along * (bx - ax), y - ay - along * (by - ay))
            if d < best[0]:
                best = (d, float(lane.get('width', 3.2)) / 2)
    return best


def signal_posts(net, junctions, stop_back_m, kerb_m=1.2):
    """-> [(junction id, edge, x, y, yaw, 'near')]: ONE signal post per approach, on the right kerb just before the junction (the
    lane's end), clear of every lane. With the stop line stop_back_m before the junction the head is that far ahead of the
    stopped car, like the city's pole: about 9 x 17 px, readable (a head 20 m away, across the junction, is 4 x 10 px)."""
    posts = []
    for junction, edge, x, y, yaw, width in stop_lines(net, junctions, stop_back_m):
        ux, uy = math.cos(yaw), math.sin(yaw)
        side = width / 2 + kerb_m

        def at(ahead):
            return x + ahead * ux + side * uy, y + ahead * uy - side * ux

        ahead = next(a for a in (stop_back_m - 0.5 - 0.5 * i for i in range(0, 12)) if _clear(net, *at(a), 0.3))
        posts.append((junction, edge, *at(ahead), yaw, 'near'))
    return posts


def _clear(net, x, y, margin):
    distance, half = road_distance(net, x, y)
    return distance > half + margin
