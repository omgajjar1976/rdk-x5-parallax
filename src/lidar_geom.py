"""What the front LiDAR says is in the way: anything solid in our lane, whatever it is. Pure (no ROS).

Points are in the car frame: x forward from the rear axle, y left, z up from the road (flat road assumed)."""

import math

import numpy as np

from lane_geom import centre_y
from planner_logic import Planner
from car import FRONT_M

LIDAR_X_M, LIDAR_Z_M = 3.95, 0.55  # mounted just ahead of the front bumper
CORRIDOR_HALF_M = 1.30  # half our width plus a margin
GROUND_Z_M, TOP_Z_M = 0.12, 2.2  # lower is road, higher passes over us
REACH_M = 30.0
# the road itself comes into view when the car squats or dips on its springs: a flat sheet a little above GROUND_Z_M (0.13 m seen, 10 Dec)
ROAD_FLAT_M, ROAD_TOP_M = 0.05, 0.30  # returns all within 5 cm of one height and none above 30 cm: road, not a thing
CLUSTER_M, MIN_POINTS = 0.5, 3  # an object is 3 returns within half a metre of depth: not one noise point
HISTORY_S, STILL_MPS = 0.8, 1.0  # an object slower than this over the ground counts as standing
LOST_S = 0.5  # a silent LiDAR stops the car


def in_path(points, fit=None):
    """-> mask of the points that are solid and inside our lane (following `fit` when there is one)."""
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    near = np.clip(x, 0.0, 25.0)  # the lane is fitted this far; straight on beyond
    centre = centre_y(fit, near) + (x - near) * (fit[1] + 50.0 * fit[2]) if fit else 0.0
    return (
        (x > FRONT_M)
        & (x < FRONT_M + REACH_M)
        & (z > GROUND_Z_M)
        & (z < TOP_Z_M)
        & (np.abs(y - centre) < CORRIDOR_HALF_M)
    )


def along_path(points, path):
    """-> (distance along the path from its first point, distance beside it) of each point; path: (x, y) from the car on."""
    p = np.asarray(path, float)
    a, d = p[:-1], p[1:] - p[:-1]
    length = np.hypot(d[:, 0], d[:, 1])
    start = np.concatenate([[0.0], np.cumsum(length)[:-1]])
    rel = points[:, None, :2] - a[None]
    t = np.clip((rel * d[None]).sum(2) / np.maximum(length**2, 1e-9), 0.0, 1.0)
    off = np.linalg.norm(rel - t[..., None] * d[None], axis=2)
    i, rows = off.argmin(1), np.arange(len(points))
    return start[i] + t[rows, i] * length[i], off[rows, i]


def nearest(points, fit=None, path=None):
    """-> (gap from the front bumper m, y, height m, points) of the nearest object in the way, or None. The way is our lane (`fit`), or
    through a junction the path itself: a parabola fitted to a turn swings metres off it, onto the posts and kerbs of the corner."""
    if path is None:
        p = points[in_path(points, fit)]
        along = p[:, 0]
    else:
        p = points[(points[:, 2] > GROUND_Z_M) & (points[:, 2] < TOP_Z_M)]
        along, beside = along_path(p, path)
        keep = (beside < CORRIDOR_HALF_M) & (along > FRONT_M) & (along < FRONT_M + REACH_M)
        p, along = p[keep], along[keep]
    if len(p) < MIN_POINTS:
        return None
    order = np.argsort(along)
    p, along = p[order], along[order]
    for i in range(len(p) - MIN_POINTS + 1):
        if along[i + MIN_POINTS - 1] - along[i] <= CLUSTER_M:
            c = p[(along >= along[i]) & (along <= along[i] + CLUSTER_M)]
            if c[:, 2].max() < ROAD_TOP_M and c[:, 2].max() - c[:, 2].min() < ROAD_FLAT_M:
                continue  # the road
            return float(along[i] - FRONT_M), float(np.median(c[:, 1])), float(c[:, 2].max()), int(len(c))
    return None


class Guard:
    """Turns successive scans into a speed limit, with the planner's own braking rules."""

    def __init__(self):
        self.seen = []  # (time, gap, own speed) of recent scans with an object
        self.gap, self.y, self.last_scan = None, None, None
        self.object_speed = None

    def see(self, found, t, ego_speed):
        self.last_scan = t
        self.gap, self.y = (None, None) if found is None else found[:2]
        self.seen = [s for s in self.seen if t - s[0] <= HISTORY_S]
        if found is None:
            return
        if self.seen and abs(found[0] - self.seen[-1][1]) > 2.0:
            self.seen = []  # a different object: its history starts now
        self.seen.append((t, found[0], ego_speed))
        self.object_speed = None
        if len(self.seen) >= 4 and self.seen[-1][0] - self.seen[0][0] >= 0.3:
            ts, gaps, own = (np.array(v) for v in zip(*self.seen))
            self.object_speed = float(np.polyfit(ts, gaps, 1)[0] + own.mean())

    def speed_cap(self, t, ego_speed):
        """-> (most the car may drive, why) or (inf, None)."""
        if self.last_scan is None:
            return math.inf, None  # no LiDAR on this car
        if t - self.last_scan > LOST_S:
            return 0.0, 'no lidar'
        if self.gap is None:
            return math.inf, None
        if self.gap <= Planner.stop_gap(ego_speed):
            return 0.0, 'lidar brake'
        if self.object_speed is not None and abs(self.object_speed) < STILL_MPS:
            return Planner.stop_speed(self.gap), 'lidar slow'
        return math.inf, None  # moving, or not yet known: the camera's following handles it


def points_from_ranges(ranges, fov_h, fov_v, x_m=LIDAR_X_M, z_m=LIDAR_Z_M):
    """A (layers, columns) range image of the mounted LiDAR -> (N, 3) points in the car frame; columns run left to right,
    layers top to bottom. Missing returns (inf) are dropped. x_m, z_m: where the LiDAR is (the front one by default)."""
    layers, cols = ranges.shape
    el = np.linspace(fov_v / 2, -fov_v / 2, layers)[:, None]
    az = np.linspace(fov_h / 2, -fov_h / 2, cols)[None, :]
    ok = np.isfinite(ranges)
    r = np.where(ok, ranges, 0.0)
    p = np.stack([x_m + r * np.cos(el) * np.cos(az), r * np.cos(el) * np.sin(az), z_m + r * np.sin(el)], -1)
    return p[ok].astype(np.float32)
