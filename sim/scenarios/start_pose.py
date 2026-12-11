#!/usr/bin/env python3
"""x,y,yaw of the car in its lane, facing along it.
city:  start_pose.py 235        <m> metres along the test route
sf:    start_pose.py 20 sf      <m> metres before the stop line of the signalled crossing (SF route, left lane)"""

import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lane_score import route_path  # noqa: E402


def sf_pose(before_m, lane_id='419633751_1'):
    import xml.etree.ElementTree as ET

    root = ET.parse(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', 'rdk_sf_net', 'sumo.net.xml')
    ).getroot()
    ox, oy = map(float, root.find('location').get('netOffset').split(','))
    lane = next(
        lane for lane in root.iter('lane') if lane.get('id') == lane_id
    )  # default: the lane that goes straight on at the crossing
    pts = [tuple(map(float, p.split(','))) for p in lane.get('shape').split()]
    length = float(lane.get('length'))
    stop_back = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', 'sf.json')))[
        'stop_back_m'
    ]
    to_go = max(0.0, length - stop_back - before_m)  # the stop line is stop_back before the lane's end
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if to_go <= seg:
            yaw = math.atan2(y1 - y0, x1 - x0)
            return x0 + to_go * math.cos(yaw) - ox, y0 + to_go * math.sin(yaw) - oy, yaw
        to_go -= seg
    raise ValueError('start beyond the lane')


if len(sys.argv) > 2 and sys.argv[2] == 'sf':
    x, y, yaw = sf_pose(float(sys.argv[1]), *sys.argv[3:4])
    print(f'{x:.3f},{y:.3f},{yaw:.4f}')
    raise SystemExit(0)
P = route_path()
i = max(10, min(int(float(sys.argv[1]) / 0.1), len(P) - 11))
d = P[i + 10] - P[i - 10]
print(f'{P[i][0]:.3f},{P[i][1]:.3f},{math.atan2(d[1], d[0]):.4f}')
