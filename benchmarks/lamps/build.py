#!/usr/bin/env python3
"""Lamp test set: render the car's left camera at many places in both worlds with every signal colour.

    python3 build.py <work dir>          writes <work dir>/{city,sf}/worlds/bench.wbt and the two controllers
    webots --batch --mode=fast <work dir>/city/worlds/bench.wbt      (and sf) -> <work dir>/<world>/frames/

City: both signalled junctions, all four approaches (the city's gantries). San Francisco: a different signal design
(single heads on posts) at junctions spread over the map. Each place is seen from several distances and two lanes, with
all heads red, amber, green and dark. A frame is named <world>_<place>_<state>.png; truth is the state in the name."""

import json
import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

SIM = pathlib.Path(__file__).resolve().parents[2] / 'sim'
sys.path.insert(0, str(SIM))
sys.path.insert(0, str(SIM / 'controllers' / 'hil_signals'))
from ego_car import HEIGHT, HFOV_DEG, WIDTH  # noqa: E402
from signals import stop_lines  # noqa: E402

CAMERA_Z = 1.72
BACK_M = (2.7, 7.0, 12.0, 19.0)  # camera behind the stop line
WEBOTS = 'https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/traffic/protos'

LAMPS = """import os
from controller import Robot

robot = Robot()
leds = [robot.getDeviceByIndex(i) for i in range(robot.getNumberOfDevices())]
# the shooter writes the colour into this file (a PROTO signal has no field the supervisor could set)
STATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'state.txt')
while robot.step(100) != -1:
    want = open(STATE).read() if os.path.exists(STATE) else ''
    for led in leds:
        name = led.getName()
        for colour, word in (('red', 'red'), ('amber', 'orange'), ('green', 'green')):
            if name.startswith(word):
                led.set(want == colour)
"""

SHOOTER = """import json, os
from controller import Supervisor

robot = Supervisor()
here = os.path.dirname(os.path.abspath(__file__))
spec = json.load(open(os.path.join(here, 'shots.json')))
out = os.path.join(here, '..', '..', 'frames')
os.makedirs(out, exist_ok=True)
camera = robot.getDevice('camera')
camera.enable(100)
me = robot.getSelf()
lamps_state = os.path.join(here, '..', 'bench_lamps', 'state.txt')
for state in ('red', 'amber', 'green', 'off'):
    with open(lamps_state, 'w') as f:
        f.write(state)
    robot.step(500)
    for name, x, y, yaw in spec['places']:
        me.getField('translation').setSFVec3f([x, y, spec['z']])
        me.getField('rotation').setSFRotation([0, 0, 1, yaw])
        robot.step(200)
        robot.step(100)
        camera.saveImage(os.path.join(out, f'{spec["world"]}_{name}_{state}.png'), 100)
print('frames written')
robot.simulationQuit(0)
"""


def shooter_node():
    return (
        'Robot {\n  name "shooter"\n  controller "shooter"\n  supervisor TRUE\n  children [\n'
        f'    Camera {{\n      name "camera"\n      width {WIDTH}\n      height {HEIGHT}\n'
        f'      fieldOfView {math.radians(HFOV_DEG):.4f}\n    }}\n  ]\n}}\n'
    )


def write(work, world, text, lights, places):
    root = work / world
    for name, code in (('bench_lamps', LAMPS), ('shooter', SHOOTER)):
        folder = root / 'controllers' / name
        folder.mkdir(parents=True, exist_ok=True)
        (folder / f'{name}.py').write_text(code)
    spec = {'world': world, 'z': CAMERA_Z, 'lights': lights, 'places': places}
    (root / 'controllers' / 'shooter' / 'shots.json').write_text(json.dumps(spec))
    (root / 'worlds').mkdir(exist_ok=True)
    (root / 'worlds' / 'bench.wbt').write_text(text + shooter_node())
    print(f'{world}: {lights} signals, {len(places)} places')


def drop(text, start):
    """Remove every top-level node that begins with `start`."""
    return re.sub(rf'^{re.escape(start)}.*?\n\}}\n', '', text, flags=re.S | re.M)


def city(work):
    text = (SIM / 'worlds' / 'rdk_city.wbt').read_text()
    for start in ('SumoInterface {', 'Robot {', 'DEF WEBOTS_VEHICLE0 ', 'DEF WEBOTS_VEHICLE1 ', 'DEF HIL_PED'):
        text = drop(text, start)
    count = 0

    def light(match):
        nonlocal count
        count += 1
        return f'DEF LIGHT{count - 1} CrossRoadsTrafficLight {{\n  controller "bench_lamps"'

    text = re.sub(r'CrossRoadsTrafficLight \{\n  controller "hil_signals"', light, text)
    assert count == 2
    places = []
    for junction, edge, x, y, yaw, _width in stop_lines(SIM / 'worlds' / 'rdk_city_net' / 'sumo.net.xml'):
        ux, uy = math.cos(yaw), math.sin(yaw)
        for k, back in enumerate(BACK_M):
            for lane, right in (('inner', -2.7), ('outer', 2.7)):  # about the middle of the incoming half
                turn = math.radians(4 if (k + (lane == 'outer')) % 2 else -4)
                px, py = x - back * ux + right * uy, y - back * uy - right * ux
                places.append(
                    (f'j{junction}e{edge}b{int(back)}{lane}', round(px, 2), round(py, 2), round(yaw + turn, 4))
                )
    write(work, 'city', text, count, places)


def sf(work, junctions=8):
    net = ET.parse(SIM / 'worlds' / 'rdk_sf_net' / 'sumo.net.xml').getroot()
    ox, oy = map(float, net.find('location').get('netOffset').split(','))
    edges = {e.get('id'): e for e in net.findall('edge') if not e.get('function')}
    chosen = []
    for j in net.findall('junction'):
        incoming = [lane.rsplit('_', 1)[0] for lane in (j.get('incLanes') or '').split()]
        incoming = [e for e in dict.fromkeys(incoming) if e in edges]
        if len(incoming) < 2:
            continue
        usable = [e for e in incoming if float(edges[e].find('lane').get('length')) > 45]
        centre = (float(j.get('x')) - ox, float(j.get('y')) - oy)
        if usable and all(math.dist(centre, c[0]) > 250 for c in chosen):
            chosen.append((centre, j.get('id'), usable[0]))
        if len(chosen) == junctions:
            break
    text = (SIM / 'worlds' / 'rdk_sf.wbt').read_text()
    text = text[: text.index('DEF WEBOTS_VEHICLE0 BmwX5 {')]
    extern = ''.join(
        f'EXTERNPROTO "{WEBOTS}/{n}.proto"\n' for n in ('TrafficLight', 'TrafficLightStandardLampGeometry')
    )
    extern += f'EXTERNPROTO "{WEBOTS}/Pole.proto"\n'
    text = text.replace('\nWorldInfo {', f'\n{extern}WorldInfo {{', 1)
    places, count = [], 0
    for _, junction, edge in chosen:
        lanes = edges[edge].findall('lane')
        shapes = [[tuple(map(float, p.split(',')[:2])) for p in lane.get('shape').split()] for lane in lanes]
        (ax, ay), (bx, by) = shapes[0][-2], shapes[0][-1]  # lane 0 is the rightmost
        yaw = math.atan2(by - ay, bx - ax)
        ux, uy = math.cos(yaw), math.sin(yaw)
        ex, ey = bx - ox, by - oy
        for ahead, aside in (
            (12.0, 3.0),
            (0.5, 3.0),
        ):  # one head across the junction, one at the line, both on the right
            px, py = ex + ahead * ux + aside * uy, ey + ahead * uy - aside * ux
            text += (
                f'DEF LIGHT{count} Robot {{\n  translation {px:.2f} {py:.2f} 0\n  rotation 0 0 1 {yaw + math.pi:.4f}\n'
                f'  name "light {count}"\n  controller "bench_lamps"\n  children [\n    Pole {{\n      slot [\n'
                '        TrafficLight {\n          lamp_geometry TrafficLightStandardLampGeometry {\n          }\n'
                '        }\n      ]\n    }\n  ]\n}\n'
            )
            count += 1
        for k, back in enumerate(BACK_M):
            for lane_no in (0, min(1, len(lanes) - 1)):
                (cx, cy), turn = shapes[lane_no][-1], math.radians(4 if (k + lane_no) % 2 else -4)
                qx, qy = cx - ox - back * ux, cy - oy - back * uy
                places.append(
                    (
                        f'j{junction}b{int(back)}l{lane_no}k{len(places)}',
                        round(qx, 2),
                        round(qy, 2),
                        round(yaw + turn, 4),
                    )
                )
    write(work, 'sf', text, count, places)


if __name__ == '__main__':
    work = pathlib.Path(sys.argv[1]).resolve()
    city(work)
    sf(work)
