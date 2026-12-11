"""Scenario script: moves the kinematic test car DEF WEBOTS_VEHICLE1 along road(1).
Outer lane -> passes the ego car -> shifts into the ego lane ahead. Positions from SUMO net (netOffset 105.11,105.00)."""

import math, os, sys
from controller import Supervisor

INNER_X, OUTER_X = -107.74, -113.21  # southbound lane centrelines (Webots coords)
START_Y, SPEED = 2.0, 20 / 3.6  # start position, 20 km/h
SHIFT_START_S, SHIFT_DUR_S = 3.0, 3.0  # begin lane change at t=3 s, take 3 s
END_Y = -60.0  # the straight (SUMO edge 1) ends near y=-62: stop there, this car does not follow curves
PARK_Y = float(os.environ.get('HIL_PARK_Y') or END_Y)  # where the car waits as a fixed obstacle (random tests move it)

# HIL_CUTIN=0 (closed-loop tests): do not drive the script - it moves by teleporting and, with an ego that is already
# moving, merges INTO it. Park in the ego lane at the end of the straight instead (a fixed obstacle).
CUTIN = os.environ.get('HIL_CUTIN', '1') == '1'
AWAY = os.environ.get('HIL_CUTIN') == 'away'  # empty-road test: take the scripted car off the road altogether
# HIL_PARK_AT=x,y,yaw: park it anywhere instead (bend tests: a standing car in our lane round the bend)
PARK_AT = [float(v) for v in os.environ.get('HIL_PARK_AT', '').split(',') if v]

# HIL_CUTIN=lead: car following test. It waits HIL_LEAD_GAP_M (bumper gap) ahead in the ego lane, drives off at
# HIL_LEAD_KMH once the ego has moved, and stops dead at END_Y (harsher than any braking).
LEAD = os.environ.get('HIL_CUTIN') == 'lead'
LEAD_SPEED, LEAD_GAP = float(os.environ.get('HIL_LEAD_KMH', '10')) / 3.6, float(os.environ.get('HIL_LEAD_GAP_M', '12'))
EGO_FRONT_M, REAR_M = 3.85, 1.04

# HIL_CUTIN=cutin: a car in the next lane, placed RELATIVE to the moving ego, drives at its own steady speed and merges
# into the ego lane. All gaps are bumper gaps (its rear minus our front, negative = beside / behind).
#   HIL_CI_START_M where it is when we have moved 0.5 m | HIL_CI_KMH its speed | HIL_CI_MERGE_M gap at which it starts to
#   move over (9999 = never: it only drives beside us) | HIL_CI_DUR_S time to move over | HIL_CI_SIDE right or left
SIDE_BY_SIDE = os.environ.get('HIL_CUTIN') == 'cutin'
CI_START, CI_KMH = float(os.environ.get('HIL_CI_START_M', '-2')), float(os.environ.get('HIL_CI_KMH', '15'))
CI_MERGE, CI_DUR = float(os.environ.get('HIL_CI_MERGE_M', '6')), float(os.environ.get('HIL_CI_DUR_S', '2.5'))
CI_X = OUTER_X if os.environ.get('HIL_CI_SIDE', 'right') == 'right' else 2 * INNER_X - OUTER_X

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
car = sup.getFromDef('WEBOTS_VEHICLE1')
tr, rot = car.getField('translation'), car.getField('rotation')
ego = sup.getFromDef('WEBOTS_VEHICLE0') if LEAD or SIDE_BY_SIDE else None
ci_t0 = ci_y0 = merge_t0 = None
ego_start = lead_start = lead_from = None
# HIL_LEAD_ROUTE=1 (lead mode, for a steering ego): the lead follows the test route round the bend and stops at its end,
# or after HIL_LEAD_STOP_S seconds of driving, dead (harsher than any real braking).
LEAD_ROUTE = LEAD and os.environ.get('HIL_LEAD_ROUTE') == '1'
LEAD_STOP_S = float(os.environ.get('HIL_LEAD_STOP_S', '1e9'))
if LEAD_ROUTE:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'scenarios'))
    from lane_score import route_path

    ROUTE, STEP = route_path(), 0.1
    # the lead never drives into the signalled intersection that starts about 291 m along the route (HIL_LEAD_END_M)
    ROUTE_LEAD_END = min(int(float(os.environ.get('HIL_LEAD_END_M', '282')) / STEP), len(ROUTE) - 40)
route_from = None
# HIL_BOX=x,y[,r,g,b]: an object the detector has no name for (a 0.8 m cube) standing on the road. Test only.
BOX = [float(v) for v in os.environ.get('HIL_BOX', '').split(',') if v]
if BOX:
    colour = BOX[2:5] if len(BOX) >= 5 else [0.55, 0.38, 0.2]  # cardboard brown
    sup.getRoot().getField('children').importMFNodeFromString(
        -1,
        'DEF HIL_BOX Solid { translation %f %f 0.4 name "hil box" children [ '
        'Shape { appearance PBRAppearance { baseColor %f %f %f roughness 0.9 metalness 0 } geometry Box { size 0.8 0.8 0.8 } } ] }'
        % (BOX[0], BOX[1], *colour),
    )
while sup.step(dt) != -1:
    if LEAD_ROUTE:
        ex, ey = ego.getPosition()[:2]
        if route_from is None:
            start = min(range(len(ROUTE)), key=lambda i: math.hypot(ROUTE[i][0] - ex, ROUTE[i][1] - ey))
            route_from, ego_start = start * STEP + EGO_FRONT_M + REAR_M + LEAD_GAP, (ex, ey)
        if lead_start is None and math.hypot(ex - ego_start[0], ey - ego_start[1]) > 0.5:
            lead_start = sup.getTime()
            print(f'lead car drives off at sim {lead_start:.2f} s', flush=True)
        driven = 0.0 if lead_start is None else min(sup.getTime() - lead_start, LEAD_STOP_S)
        i = min(int((route_from + LEAD_SPEED * driven) / STEP), ROUTE_LEAD_END)
        a, b = ROUTE[max(i - 5, 0)], ROUTE[i + 5]
        tr.setSFVec3f([float(ROUTE[i][0]), float(ROUTE[i][1]), 0.4])
        rot.setSFRotation([0, 0, 1, math.atan2(b[1] - a[1], b[0] - a[0])])
        continue
    if PARK_AT:
        tr.setSFVec3f([PARK_AT[0], PARK_AT[1], 0.4])
        rot.setSFRotation([0, 0, 1, PARK_AT[2]])
        continue
    if SIDE_BY_SIDE:
        ey, t = ego.getPosition()[1], sup.getTime()
        if ego_start is None:
            ego_start = ey
        if ci_t0 is None:
            ci_y0 = ey - EGO_FRONT_M - REAR_M - CI_START  # rides along until we move
            if ego_start - ey > 0.5:
                ci_t0 = t
        y = ci_y0 if ci_t0 is None else max(ci_y0 - CI_KMH / 3.6 * (t - ci_t0), END_Y)
        gap = (ey - y) - EGO_FRONT_M - REAR_M
        if ci_t0 is not None and merge_t0 is None and gap >= CI_MERGE:
            merge_t0 = t
            print(f'cut-in starts at sim {t:.2f} s, bumper gap {gap:.1f} m', flush=True)
        a = 0.0 if merge_t0 is None else min((t - merge_t0) / CI_DUR, 1.0)
        x = CI_X + (INNER_X - CI_X) * (1 - math.cos(math.pi * a)) / 2
        yaw = -math.pi / 2 + (
            math.atan2((INNER_X - CI_X) * math.pi / 2 * math.sin(math.pi * a) / CI_DUR, max(CI_KMH / 3.6, 0.5))
            if 0 < a < 1 and y > END_Y
            else 0.0
        )
        tr.setSFVec3f([x, y, 0.4])
        rot.setSFRotation([0, 0, 1, yaw])
        continue
    if LEAD:
        ey = ego.getPosition()[1]
        if ego_start is None:
            ego_start, lead_from = ey, ey - EGO_FRONT_M - REAR_M - LEAD_GAP
        if lead_start is None and ego_start - ey > 0.5:
            lead_start = sup.getTime()
            print(f'lead car drives off at sim {lead_start:.2f} s', flush=True)
        y = max(lead_from - LEAD_SPEED * (sup.getTime() - lead_start if lead_start is not None else 0.0), END_Y)
        tr.setSFVec3f([INNER_X, y, 0.4])
        rot.setSFRotation([0, 0, 1, -math.pi / 2])
        continue
    t = sup.getTime() if CUTIN else 1e9
    y = max(START_Y - SPEED * t, END_Y if CUTIN else PARK_Y)
    a = min(max((t - SHIFT_START_S) / SHIFT_DUR_S, 0.0), 1.0)
    s = (1 - math.cos(math.pi * a)) / 2  # smooth 0..1
    x = OUTER_X + (INNER_X - OUTER_X) * s
    yaw = (
        -math.pi / 2 + math.atan2((INNER_X - OUTER_X) * math.pi / 2 * math.sin(math.pi * a) / SHIFT_DUR_S, SPEED)
        if 0 < a < 1
        else -math.pi / 2
    )
    tr.setSFVec3f([-180.0, y, 0.4] if AWAY else [x, y, 0.4])
    rot.setSFRotation([0, 0, 1, yaw])
