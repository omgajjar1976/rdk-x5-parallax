"""Reference for the dashboard's calculations (simulator truth lined up with what the car measured). The C++ helpers in
tools/dashboard_cpp/logic.hpp must give the same results: test_dash_cpp.py."""

import math
import struct

import cv2
import numpy as np

CAM_FORWARD_M = 1.72  # camera ahead of the car's rear axle (the pose in gt.jsonl)
REAR_BUMPER_M = 1.04  # a vehicle's rear end behind its reference point (what the camera sees of a car ahead)
PED_ID = 'HIL_PED'


def actor_in_car(g, a):
    """Actor `a` of a gt.jsonl row `g` -> (x forward from the camera, y left) in metres."""
    dx, dy = a['x'] - g['x'], a['y'] - g['y']
    c, s = math.cos(g['yaw']), math.sin(g['yaw'])
    return c * dx + s * dy - CAM_FORWARD_M, -s * dx + c * dy


def true_distance(a, x):
    """Camera-to-surface distance for an actor at planar depth x: the rear bumper of a vehicle, the middle of a person."""
    return x if a['id'].startswith(PED_ID) else x - REAR_BUMPER_M


def match_truth(g, box, z, fx, cx):
    """Which actor of gt row `g` the box shows: -> (id, true distance m) or None.
    The actor must be ahead and its bearing must fall inside the box; of those, the one closest to the measured z, and within 3 m or 30 % of it
    (a farther one is another object seen through the same bearing, or the box is a false detection)."""
    best = None
    for a in g['actors']:
        x, y = actor_in_car(g, a)
        if x < 1.0:
            continue
        u = cx - fx * y / x
        if not box[0] - 0.15 * (box[2] - box[0]) <= u <= box[2] + 0.15 * (box[2] - box[0]):
            continue
        d = true_distance(a, x)
        if z == z and abs(d - z) > max(3.0, 0.3 * z):  # nothing real at that distance behind the box: no truth for it
            continue
        key = abs(d - z) if z == z else d
        if best is None or key < best[0]:
            best = (key, a['id'], d)
    return None if best is None else best[1:]


def parse_xwd(data):
    """`xwd` output (4 bytes per pixel, little-endian; X reports 24 bits for depth-24 visuals) -> (h, w, 3) BGR array, or None for anything else."""
    if len(data) < 100:
        return None
    h = struct.unpack('>25I', data[:100])
    size, w, ht, order, bpp, bpl, ncolors = h[0], h[4], h[5], h[7], h[11], h[12], h[19]
    off = size + 12 * ncolors
    if order != 0 or bpl < 4 * w or bpp not in (24, 32) or len(data) < off + bpl * ht:
        return None
    return np.frombuffer(data, np.uint8, bpl * ht, off).reshape(ht, bpl // 4, 4)[:, :w, :3]


def nearest_row(rows, t):
    """The row of `rows` (list of dicts with 't', oldest first) closest in time to t, or None."""
    if not rows:
        return None
    return min(rows[-200:], key=lambda r: abs(r['t'] - t))


def stats(errors):
    """-> (n, median |error|, 95th percentile |error|) of a list of metres, or None when empty."""
    if not errors:
        return None
    e = np.abs(errors)
    return len(e), float(np.median(e)), float(np.percentile(e, 95))


def top_down(tracker, grey):
    """The road seen from above, drawn the way it is shown: FAR at the top. (The tracker's own rows start at the near end.)"""
    return cv2.remap(grey, tracker.map_u, tracker.map_v, cv2.INTER_LINEAR, borderValue=0)[::-1]


def path_in_car(path, g):
    """World points of `path` ahead of the car of gt row `g` -> car frame of the lane fit: x forward from the REAR AXLE, y left."""
    i = int(np.argmin(np.hypot(path[:, 0] - g['x'], path[:, 1] - g['y'])))
    q = path[i : i + 320] - (g['x'], g['y'])
    c, s = math.cos(g['yaw']), math.sin(g['yaw'])
    return np.c_[c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]]


def box_xywh(box):
    """The dashboard keeps boxes as corners (x0, y0, x1, y1); the planner's helpers take (x, y, width, height)."""
    return box[0], box[1], box[2] - box[0], box[3] - box[1]
