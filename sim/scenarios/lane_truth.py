"""True lane centres from the SUMO net, in Webots world coordinates. For SCORING only: nothing that drives reads this."""

import math
import os
import xml.etree.ElementTree as ET

import numpy as np

NET = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', 'rdk_city_net', 'sumo.net.xml')


def lanes(step=0.25):
    """{lane id: (N, 2) points every `step` m} for every lane, junction lanes included."""
    root = ET.parse(NET).getroot()
    ox, oy = (float(v) for v in root.find('location').get('netOffset').split(','))
    out = {}
    for lane in root.iter('lane'):
        p = np.array([[float(v) for v in s.split(',')][:2] for s in lane.get('shape').split()]) - (ox, oy)
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        s = np.r_[np.arange(0, d[-1], step), d[-1]]
        out[lane.get('id')] = np.c_[np.interp(s, d, p[:, 0]), np.interp(s, d, p[:, 1])]
    return out


def route(ids, all_lanes):
    return np.vstack([all_lanes[i] for i in ids])


def in_car(path, x, y, yaw):
    """path (world) -> car frame of a car at (x, y, yaw): x forward, y left."""
    d = path - (x, y)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]
