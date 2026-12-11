#!/usr/bin/env python3
"""Renders the town for inspection: python3 town_view.py <work dir>
Writes <work dir>/frames/*.png (top-down overview, every junction from above, the driver's view from all 36 stop points, close-ups).
Runs Webots on a virtual display (sim/scenarios/hidden.sh); the pictures are what a person looks at to judge the town."""

import json
import os
import math
import pathlib
import re
import shutil
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_town as T  # noqa: E402

work = pathlib.Path(sys.argv[1]).resolve()
CAMERA_Z = 1.72


def axis_angle(columns):
    """Rotation matrix (columns = the camera's x, y, z axes in the world) -> Webots axis-angle."""
    (a, d, g), (b, e, h), (c, f, i) = columns  # column vectors -> m[row][col]
    m = [[a, b, c], [d, e, f], [g, h, i]]
    angle = math.acos(max(-1.0, min(1.0, (m[0][0] + m[1][1] + m[2][2] - 1) / 2)))
    if angle < 1e-9:
        return (0, 0, 1, 0)
    if abs(angle - math.pi) < 1e-6:
        x = math.sqrt(max(0, (m[0][0] + 1) / 2))
        y = math.sqrt(max(0, (m[1][1] + 1) / 2))
        z = math.sqrt(max(0, (m[2][2] + 1) / 2))
        return (x, y, z, math.pi)
    k = 1 / (2 * math.sin(angle))
    return ((m[2][1] - m[1][2]) * k, (m[0][2] - m[2][0]) * k, (m[1][0] - m[0][1]) * k, angle)


def down(north_up=True):
    """Looking straight down, image up = north (+y), image right = east (+x)."""
    return axis_angle(((0, 0, -1), (-1, 0, 0), (0, 1, 0)))


def eye(yaw, pitch=0.0):
    fx, fy = math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch)
    fz = -math.sin(pitch)
    left = (-math.sin(yaw), math.cos(yaw), 0.0)
    up = (-math.cos(yaw) * math.sin(pitch), -math.sin(yaw) * math.sin(pitch), math.cos(pitch))
    return axis_angle(((fx, fy, fz), left, up))


shots = []
ctr = T.centres()
span = (T.GRID - 1) * T.SPACING + 2 * (T.HALF + T.ARM + T.STUB)
shots.append(('overview', 'big', 0, 0, span * 0.62, down(), 8))
shots.append(('overview_oblique', 'big', -150.0, -190.0, 90.0, eye(math.atan2(190, 150) * 0 + 0.7, 0.45), 8))
for (i, j), (x, y) in ctr.items():
    shots.append((f'top_{T.node_id(i, j)}', 'top', x, y, 60, down(), 8))
# the driver's view at each stop point: the car's camera is 2.7 m before the stop line (rear axle 4.4 m), in the right lane
heading = {'W': 0.0, 'S': math.pi / 2, 'E': math.pi, 'N': -math.pi / 2}  # the arm a car comes from -> its heading
for (i, j), (x, y) in ctr.items():
    for arm, (dx, dy) in T.ARMS.items():
        yaw = heading[arm]
        tx, ty = math.cos(yaw), math.sin(yaw)
        rx, ry = ty, -tx  # right of travel
        back = T.HALF + T.ARM + 2.7
        px, py = x + dx * back + rx * T.LANE_W * 1.5, y + dy * back + ry * T.LANE_W * 1.5
        shots.append((f'eye_{T.node_id(i, j)}_{arm}', 'eye', px, py, CAMERA_Z, eye(yaw), 8))
# the centre junction's four approaches once more with the other road group green
for arm in T.ARMS:
    yaw = heading[arm]
    tx, ty = math.cos(yaw), math.sin(yaw)
    rx, ry = ty, -tx
    dx, dy = T.ARMS[arm]
    back = T.HALF + T.ARM + 2.7
    shots.append(
        (
            f'eyeB_J11_{arm}',
            'eye',
            dx * back + rx * T.LANE_W * 1.5,
            dy * back + ry * T.LANE_W * 1.5,
            CAMERA_Z,
            eye(yaw),
            21,
        )
    )
# close-ups from above of one arm of each junction: crossing + stop line
for (i, j), (x, y) in ctr.items():
    shots.append((f'arm_{T.node_id(i, j)}_E', 'top', x + T.HALF + T.ARM * 0.9, y, 14, down(), 8))
# a gantry seen from beside, a stub's end, a building from the street
x, y = ctr[(1, 1)]
shots.append(('gantry_NE', 'eye', x + 26, y + 24, 5.0, eye(math.atan2(-24, -26), 0.1), 8))
shots.append(
    (
        'stub_end',
        'eye',
        -(T.GRID - 1) / 2 * T.SPACING - T.HALF - T.ARM - 6,
        0 - T.LANE_W * 1.5,
        CAMERA_Z,
        eye(math.pi),
        8,
    )
)
shots.append(('street_level', 'eye', -T.SPACING, T.HALF + T.ARM + 8, CAMERA_Z, eye(0.0), 8))

# ONLY=<prefix>: just the shots whose name starts with it (a quick look at one thing)
if os.environ.get('ONLY'):
    shots = [sh for sh in shots if sh[0].startswith(os.environ['ONLY'])]
shots.append(
    ('left_arrow_on', 'eye', -101.18, -T.LANE_W * 0.5, CAMERA_Z, eye(0.0), 38)
)  # the left lane of J01's west arm, left arrow phase (A left 34-45 s)
shots.append(('j11_t116', 'eye', -22.2, -T.LANE_W * 1.5, CAMERA_Z, eye(0.0), 116))
shots.append(('j11_t60', 'eye', -22.2, -T.LANE_W * 1.5, CAMERA_Z, eye(0.0), 60))
shots.append(
    ('j10_red', 'eye', -8.06, -79 + 22.2, CAMERA_Z, eye(-math.pi / 2), 150)
)  # J10's north arm while B is red (B straight green 129-141 s, then red to 185 s)
shots.append(
    ('j10_drive', 'eye', -7.6, -55.1 - 0.0 + 1.72, 1.70, eye(-1.49), 150)
)  # the pose the car stood in at J10 in the run that read the red lamps as nothing
shots.append(('j10_green', 'eye', -8.06, -79 + 22.2, CAMERA_Z, eye(-math.pi / 2), 190))
shots.append(
    ('j11_turn', 'eye', -14.5 + 1.72 * math.cos(-0.14), -8.3 + 1.72 * math.sin(-0.14), 1.70, eye(-0.14), 20)
)  # where the car stood when its LiDAR saw something 2.6 m ahead, 4.7 m right
shots.append(
    ('j11_left_on', 'eye', -22.2, -T.LANE_W / 2, 1.70, eye(0.0), 36)
)  # J11's west arm, the left lane, the left arrow green (A left 34-40 s of the cycle)
shots.append(
    ('j02_left_on', 'eye', -79 + 10.75 + 8.75 + 2.7, 79 + T.LANE_W / 2, 1.70, eye(math.pi), 92)
)  # J02's east arm, the left lane, the left arrow green (A left 34-40 s of the cycle, 2nd cycle)
shots.append(('j02_left_red', 'eye', -79 + 10.75 + 8.75 + 2.7, 79 + T.LANE_W / 2, 1.70, eye(math.pi), 80))
shots.append(('left_arrow_off', 'eye', -101.18, -T.LANE_W * 0.5, CAMERA_Z, eye(0.0), 20))

# ---- the scratch Webots project
if work.exists():
    shutil.rmtree(work)
(work / 'worlds').mkdir(parents=True)
for c in ('hil_signals',):
    shutil.copytree(HERE / 'controllers' / c, work / 'controllers' / c)
(work / 'controllers' / 'shot').mkdir(parents=True)
text = (HERE / 'worlds' / 'rdk_town.wbt').read_text()
text = re.sub(r'SumoInterface \{.*?\n\}\n', '', text, flags=re.S)
text = re.sub(r'Fog \{.*?\n\}\n', '', text, flags=re.S)  # the city header's fog would wash out the views from above
text = re.sub(
    r'DEF WEBOTS_VEHICLE0 BmwX5 \{.*?\n\}\n', '', text, flags=re.S
)  # the car would stand in some of the views
text = re.sub(r'Viewpoint \{.*?\n\}\n', 'Viewpoint {\\n  position 0 0 100\\n  near 1\\n}\\n', text, count=1, flags=re.S)
text += """Robot {
  name "photographer"
  controller "shot"
  supervisor TRUE
  children [
    Camera { name "big" width 1600 height 1200 fieldOfView 1.2 near 2 }
    Camera { name "top" width 960 height 720 fieldOfView 1.0 }
    Camera { name "eye" width 640 height 352 fieldOfView 1.6895 }
  ]
}
"""
(work / 'worlds' / 'town.wbt').write_text(text)
(work / 'controllers' / 'shot' / 'shots.json').write_text(json.dumps(shots))
(work / 'controllers' / 'shot' / 'shot.py').write_text("""import json, os
from controller import Supervisor
r = Supervisor()
here = os.path.dirname(os.path.abspath(__file__))
shots = json.load(open(os.path.join(here, 'shots.json')))
out = os.path.join(here, '..', '..', 'frames')
os.makedirs(out, exist_ok=True)
cams = {k: r.getDevice(k) for k in ('big', 'top', 'eye')}
for c in cams.values():
    c.enable(64)
me = r.getSelf()
for name, cam, x, y, z, rot, t in sorted(shots, key=lambda s: s[6]):
    while r.getTime() < t:
        r.step(64)
    me.getField('translation').setSFVec3f([x, y, z])
    me.getField('rotation').setSFRotation(list(rot))
    r.step(64); r.step(64); r.step(64)
    cams[cam].saveImage(os.path.join(out, name + '.png'), 100)
print('shots written', len(shots))
r.simulationQuit(0)
""")
print(len(shots), 'shots; world', work / 'worlds' / 'town.wbt')
subprocess.run(
    [
        'bash',
        '-c',
        f'cd {work} && timeout 900 {HERE}/scenarios/hidden.sh webots --batch --mode=fast --stdout --stderr {work}/worlds/town.wbt > {work}/render.log 2>&1',
    ]
)
frames = sorted((work / 'frames').glob('*.png')) if (work / 'frames').exists() else []
print(len(frames), 'frames written')
errors = [
    l
    for l in (work / 'render.log').read_text(errors='replace').splitlines()
    if re.search(r'ERROR|error:|Traceback|cannot|Failed', l) and 'DBus' not in l
]
print('errors in the Webots log:', len(errors))
[print('  ', e[:200]) for e in errors[:8]]
