"""Build worlds/rdk_city.wbt from Webots' city.wbt: GS130W-like stereo pair on the BMW X5,
SUMO traffic, two walking pedestrians. Re-run after editing the constants below."""

import json, math, os, pathlib, re, shutil
import ego_car
from ego_car import BASELINE, HEIGHT, HFOV_DEG, WIDTH
from signals import add_signals, stop_line_nodes, stop_lines

W = pathlib.Path('/usr/local/webots/projects/vehicles/worlds')
OUT = pathlib.Path(__file__).resolve().parent / 'worlds'
EGO_CONTROLLER = os.environ.get('EGO_CONTROLLER', 'ros_bridge')  # or stereo_recorder for offline capture

src = (W / 'city.wbt').read_text()
protos = (
    'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/default/protos/SumoInterface.proto"\n'
    'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/humans/pedestrian/protos/Pedestrian.proto"\n'
)
# SUMO spawns traffic from these models; Webots requires them declared IMPORTABLE in the world
protos += ''.join(
    l + '\n' for l in (W / 'city_traffic.wbt').read_text().splitlines() if l.startswith('IMPORTABLE EXTERNPROTO')
)
# the scripted test car is placed in the file, so its PROTO must be a regular declaration
protos += 'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/vehicles/protos/tesla/TeslaModel3Simple.proto"\n'
head_end = src.index('\n\n') + 2  # after the "#VRML_SIM" header line
src = src[:head_end] + protos + src[head_end:]

ego = src.index('BmwX5 {')
assert src.count('controller "autonomous_vehicle"') == 1
src = src.replace('controller "autonomous_vehicle"', f'controller "{EGO_CONTROLLER}"\n  supervisor TRUE')
a = src.index('sensorsSlotTop [', ego)
b = src.index('sensorsSlotCenter [', ego)
src = src.replace(
    'translation -45 45.88 0.4\n  rotation 0 0 1 3.14159', 'translation -107.74 -6 0.4\n  rotation 0 0 1 -1.5708', 1
)
a = src.index('sensorsSlotTop [', ego)
b = src.index('sensorsSlotCenter [', ego)
src = src[:a] + 'sensorsSlotTop [\n' + ego_car.top_slot() + '  ]\n  ' + src[b:]

src = src.replace('\nBmwX5 {', '\nDEF WEBOTS_VEHICLE0 BmwX5 {', 1)  # SUMO traffic reacts to it
src += """DEF WEBOTS_VEHICLE1 TeslaModel3Simple {
  translation -113.21 2 0.4
  rotation 0 0 1 -1.5708
  name "lane_changer"
}
Robot {
  name "scenario"
  controller "lane_change_actor"
  supervisor TRUE
}
SumoInterface {
  gui FALSE
}
PedestrianCrossing {
  translation -105 -35 -0.06
  rotation 0 0 1 3.14159
  name "hil crossing"
}
DEF HIL_PED_A Pedestrian {
  translation -95 -34 1.27
  name "pedestrian_a"
  controllerArgs ["--trajectory=-95 -34, -116 -34", "--speed=1.2"]
}
DEF HIL_PED_B Pedestrian {
  translation -116 -36 1.27
  name "pedestrian_b"
  controllerArgs ["--trajectory=-116 -36, -95 -36", "--speed=1.0"]
  shirtColor 0.8 0.2 0.2
}
"""
src = re.sub(r'\nOilBarrel \{.*?\n\}', '', src, flags=re.S)  # barrels sat in the driving lanes
# chase view that rides with the car (city only): about 46 m behind and 14 m up, so the road and bend ahead are in view
if 'translation -107.74 -6 0.4' in src:
    src = re.sub(
        r'Viewpoint \{.*?\n\}',
        'Viewpoint {\n  orientation 0.118864 0.118864 -0.985770 1.585128\n  position -107.74 40.00 13.70\n  near 1\n  follow "vehicle"\n  followType "Mounted Shot"\n  followSmoothness 0\n}',
        src,
        count=1,
        flags=re.S,
    )
# junction 16 has signals: its lamps follow our timetable, and SUMO gets the same one below
assert src.count('CrossRoadsTrafficLight {') == 1
src = src.replace('CrossRoadsTrafficLight {', 'CrossRoadsTrafficLight {\n  controller "hil_signals"')
# junction 17, next on the route, was give-way with one stray lamp on its own timer: give it the same signals
src, n = re.subn(r'GenericTrafficLight \{.*?\n\}\n', '', src, flags=re.S)
assert n == 1
src += 'CrossRoadsTrafficLight {\n  controller "hil_signals"\n  translation -45 45 0\n  name "signals 17"\n}\n'
# the car's own unread scanner is replaced by our front LiDAR
front = re.compile(r'(DEF WEBOTS_VEHICLE0 BmwX5 \{.*?sensorsSlotFront \[)\n\s*SickLms291 \{[^}]*\}\n', re.S)
src, n = front.subn(lambda m: m.group(1) + '\n' + ego_car.FRONT_LIDAR, src, count=1)
assert n == 1
OUT.mkdir(exist_ok=True)
(OUT / 'rdk_city.wbt').write_text(src)
# the route files beside the net are kept: they are the recorded traffic, which the source copy would replace
kept = (
    shutil.ignore_patterns('sumo.rou*.xml', 'sumo.trip.xml')
    if (OUT / 'rdk_city_net' / 'sumo.rou.xml').exists()
    else None
)
shutil.copytree(W / 'city_net', OUT / 'rdk_city_net', dirs_exist_ok=True, ignore=kept)
# live traffic through the ego's straight (road(1) = SUMO edge 1), on top of the citywide routes
(OUT / 'rdk_city_net' / 'hil_flows.rou.xml').write_text("""<routes>
  <route id="r_south" edges="-0 1 -2"/>
  <route id="r_north" edges="2 -1 0"/>
  <flow id="south" route="r_south" begin="0" end="3600" period="6" departLane="best" departSpeed="max"/>
  <flow id="north" route="r_north" begin="0" end="3600" period="5" departLane="best" departSpeed="max"/>
</routes>
""")
add_signals(OUT / 'rdk_city_net' / 'sumo.net.xml')
# painted stop lines, set back from each signalled junction to where the lamps are in view
with open(OUT / 'rdk_city.wbt', 'a') as world:
    world.write(stop_line_nodes(stop_lines(OUT / 'rdk_city_net' / 'sumo.net.xml')))
cfg = OUT / 'rdk_city_net' / 'sumo.sumocfg'
cfg.write_text(cfg.read_text().replace('value="sumo.rou.xml"', 'value="sumo.rou.xml,hil_flows.rou.xml"'))
fx = (WIDTH / 2) / math.tan(math.radians(HFOV_DEG) / 2)
(OUT.parent / 'data').mkdir(exist_ok=True)
(OUT.parent / 'data' / 'sim_stereo_calib.yaml').write_text(
    f'width: {WIDTH}\nheight: {HEIGHT}\nfx: {fx:.3f}\nfy: {fx:.3f}\ncx: {WIDTH / 2}\ncy: {HEIGHT / 2}\nbaseline_m: {BASELINE}\n'
)
import make_map  # noqa: E402

(OUT.parent.parent / 'config' / 'maps' / 'city_map.json').write_text(
    json.dumps(make_map.export(OUT / 'rdk_city_net' / 'sumo.net.xml', 'city'), separators=(',', ':'))
)
print('wrote', OUT / 'rdk_city.wbt', 'fx=%.1f' % fx)
