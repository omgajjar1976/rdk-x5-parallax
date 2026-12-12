"""Replay a logged drive (gt.jsonl) and film it from a drone behind the car, or with FRONT=1 from the car's own left camera. Signals run on the
simulator's clock, so their colours match the drive. Used by tools/replay_video.py (env GT, TIMES, SHOT_DIR)."""
import bisect, json, math, os
from controller import Supervisor

robot = Supervisor()
step = int(robot.getBasicTimeStep())
cam = robot.getDevice('top')
on = False
me = robot.getSelf()
car = robot.getFromDef('WEBOTS_VEHICLE0')
gt = [json.loads(l) for l in open(os.environ['GT']) if l.strip()]
ts = [g['t'] for g in gt]
yaws = [gt[0]['yaw']]
for g in gt[1:]:
    yaws.append(yaws[-1] + math.atan2(math.sin(g['yaw'] - yaws[-1]), math.cos(g['yaw'] - yaws[-1])))
want = [float(v) for v in open(os.environ['TIMES']).read().split()]
D, H, PITCH = float(os.environ.get('D', 24)), float(os.environ.get('H', 12)), float(os.environ.get('PITCH', 0.30))
z = car.getField('translation').getSFVec3f()[2]
cam_yaw, n, t = None, 0, 0.0


ids = sorted({a['id'] for g in gt for a in g['actors'] if not a['id'].startswith('HIL')})  # the other cars of that drive
KINDS = ['ToyotaPriusSimple', 'LincolnMKZSimple', 'CitroenCZeroSimple', 'TeslaModel3Simple', 'RangeRoverSportSVRSimple']
COLOURS = ['0.85 0.85 0.87', '0.12 0.14 0.18', '0.1 0.25 0.55', '0.7 0.72 0.75', '0.9 0.65 0.05']
children = robot.getRoot().getField('children')
others = {}
for i, name in enumerate(ids):
    children.importMFNodeFromString(-1, f'DEF R_{i} {KINDS[i % 5]} {{ translation {i * 6} 300 0.4 name "r_{i}" color {COLOURS[i % 5]} }}')
    others[name] = robot.getFromDef(f'R_{i}')


def place_others(t):
    i = min(max(bisect.bisect_right(ts, t) - 1, 0), len(ts) - 2)
    now = {a['id']: a for a in gt[i]['actors']}
    then = {a['id']: a for a in gt[i + 1]['actors']}
    f = min(max((t - ts[i]) / (ts[i + 1] - ts[i] or 1), 0.0), 1.0)
    for k, (name, node) in enumerate(others.items()):
        a = now.get(name)
        if node is None:
            continue
        if a is None:
            node.getField('translation').setSFVec3f([k * 6, 300, 0.4])
            continue
        b = then.get(name, a)
        node.getField('translation').setSFVec3f([a['x'] + f * (b['x'] - a['x']), a['y'] + f * (b['y'] - a['y']), 0.4])
        node.getField('rotation').setSFRotation([0, 0, 1, a['yaw']])
        node.resetPhysics()


def pose(t):
    i = min(max(bisect.bisect_right(ts, t) - 1, 0), len(ts) - 2)
    f = min(max((t - ts[i]) / (ts[i + 1] - ts[i] or 1), 0.0), 1.0)
    a, b = gt[i], gt[i + 1]
    return a['x'] + f * (b['x'] - a['x']), a['y'] + f * (b['y'] - a['y']), yaws[i] + f * (yaws[i + 1] - yaws[i])


def quat(yaw, pitch):  # axis-angle of Rz(yaw) Ry(pitch)
    cz, sz, cy, sy = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    w, x, y, zz = cz * cy, -sz * sy, cz * sy, sz * cy
    w = max(-1.0, min(1.0, w))
    s = math.sqrt(1 - w * w) or 1.0
    return [x / s, y / s, zz / s, 2 * math.acos(w)]


while n < len(want) and robot.step(step) != -1:
    t = robot.getTime()
    x, y, yaw = pose(t)
    car.getField('translation').setSFVec3f([x, y, z])
    car.getField('rotation').setSFRotation([0, 0, 1, yaw])
    car.resetPhysics()
    place_others(t)
    k = 1 - math.exp(-step / 1000 / 0.9)
    cam_yaw = yaw if cam_yaw is None else cam_yaw + k * (yaw - cam_yaw)
    if os.environ.get('FRONT'):  # the car's own left camera instead of the drone
        c, sn = math.cos(yaw), math.sin(yaw)
        me.getField('translation').setSFVec3f([x + 1.72 * c - 0.04 * sn, y + 1.72 * sn + 0.04 * c, 1.70])
        me.getField('rotation').setSFRotation([0, 0, 1, yaw])
    else:
        me.getField('translation').setSFVec3f([x - D * math.cos(cam_yaw), y - D * math.sin(cam_yaw), H])
        me.getField('rotation').setSFRotation(quat(cam_yaw, PITCH))
    if on and t >= want[n]:
        cam.saveImage(f"{os.environ['SHOT_DIR']}/{n:05d}.jpg", 94)
        n += 1
        if n >= len(want) or want[n] - t > 3 * step / 1000:  # the next frame is far off: stop rendering until then
            cam.disable()
            on = False
    elif not on and t >= want[n] - 1.5 * step / 1000:
        cam.enable(step)
        on = True
robot.simulationQuit(0)
