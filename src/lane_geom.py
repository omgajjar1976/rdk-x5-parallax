"""Lane from painted lines in the left camera image, and the steering that follows it. Pure (no ROS).

Car frame: x forward from the rear axle, y to the left, metres. The road is taken to be flat and the camera level.
Lane model: centre y(x) = c0 + c1 x + c2 x^2, its two lines at y(x) +/- half.

  image -> top-view of the road ahead -> thin bright marks (a top-hat drops anything wider, such as crossing stripes)
  or, with a segmentation network: its lane-line mask -> top-view
  -> points matched to the two lines predicted by the last fit, nearest rows first, so a curve is followed outwards
"""

import cv2
import numpy as np

from car import MAX_STEER_RAD, WHEELBASE_M

LANE_WIDTH_M = 5.38  # between the line centres, unless the map says otherwise (the city world's)
HALF_M = LANE_WIDTH_M / 2  # half of it: the lines are at the centre +/- this
HALF_BELOW_M, HALF_ABOVE_M = 0.69, 0.71  # a fit this far from half the expected width is not our lane
X_MIN, X_MAX, X_STEP = 7.0, 25.0, 0.25  # nearer than 7 m the bonnet hides the road
Y_MAX, Y_STEP = 10.0, 0.05
MARK_M = 0.6  # marks narrower than this are lane lines
MASK_MARK_M = (
    1.0  # a network draws a line wider than its paint, more so far ahead; a stop line or crossing is far wider still
)
CONTRAST = 40  # grey levels above the road around a mark
ACROSS_SHARE, ACROSS_WIDTH = (
    0.4,
    0.7,
)  # a mask row lit over this much of the lane's middle (this share of its half width) is paint ACROSS
ACROSS_MARGIN_M = 0.5  # our lane: a stop line, where the junction starts; the lines are fitted up to this far before it
GATES = (
    (11.0, 1.1),
    (14.0, 0.9),
    (18.0, 0.7),
    (X_MAX, 0.6),
    (X_MAX, 0.4),
)  # (how far ahead, how far from the predicted line) per pass
ACQUIRE_AFTER = 4  # frames without a lane before the search widens: the last fit may be 1.5 m off (a turn), but is still the best guide to
ACQUIRE_GATES = (
    (11.0, 2.2),
    (14.0, 1.6),
    (18.0, 1.1),
    (X_MAX, 0.7),
    (X_MAX, 0.4),
)  # WHICH lane (the one next to it is 5.4 m away)


class LaneTracker:
    def __init__(self, fx, fy, cx, cy, cam_height_m, cam_forward_m, cam_left_m=0.0, lane_width_m=LANE_WIDTH_M):
        self.half = lane_width_m / 2
        self.xs = np.arange(X_MIN, X_MAX + 1e-6, X_STEP)
        self.ys = np.arange(Y_MAX, -Y_MAX - 1e-6, -Y_STEP)  # column 0 is the leftmost
        z = (self.xs - cam_forward_m)[:, None]
        self.map_u = (cx - fx * (self.ys[None, :] - cam_left_m) / z).astype(np.float32)
        self.map_v = np.repeat((cy + fy * cam_height_m / z).astype(np.float32), len(self.ys), 1)
        self.kernel = np.ones((1, int(MARK_M / Y_STEP) | 1), np.uint8)
        self.fit = None  # (c0, c1, c2, half)
        self.misses = 0  # frames in a row without a lane
        self.source = 'paint'  # where the last frame's points came from: 'network' or 'paint'

    def marks(self, grey):
        """-> (N, 2) array of (x, y) road points on thin bright marks."""
        top = cv2.remap(grey, self.map_u, self.map_v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        ridge = cv2.morphologyEx(top, cv2.MORPH_TOPHAT, self.kernel)
        return self._points(ridge > CONTRAST, MARK_M)

    def mask_marks(self, mask):
        """-> road points on the lines of a network's mask (image-sized, non-zero = lane line), up to the first paint across our lane:
        inside a junction the network also marks crossings and stray stripes, which are not our lines."""
        lit = (
            cv2.remap(mask, self.map_u, self.map_v, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
            > 0
        )
        points = self._points(lit, MASK_MARK_M)
        c0, c1, c2, half = self.fit if self.fit is not None else (0.0, 0.0, 0.0, self.half)
        middle = np.abs(self.ys[None, :] - (c0 + c1 * self.xs + c2 * self.xs**2)[:, None]) < ACROSS_WIDTH * half
        across = np.nonzero((lit & middle).sum(1) > ACROSS_SHARE * np.maximum(middle.sum(1), 1))[0]
        if len(across):
            points = points[points[:, 0] < self.xs[across[0]] - ACROSS_MARGIN_M]
        return points

    def _points(self, lit, widest_m):
        """The middle of every run of lit top-view pixels across the road that is narrow enough to be a line."""
        on = np.zeros((lit.shape[0], lit.shape[1] + 2), np.int8)
        on[:, 1:-1] = lit
        step = np.diff(on, axis=1)
        r, start = np.nonzero(step == 1)
        _, end = np.nonzero(step == -1)  # same order: runs do not cross rows
        keep = (end - start) * Y_STEP <= widest_m
        mid = (start[keep] + end[keep] - 1) / 2.0
        return np.c_[self.xs[r[keep]], Y_MAX - mid * Y_STEP]

    def set_prior(self, fit):
        """Search from this fit next (the line the planner holds while crossing a junction). Only a hint: the misses go on counting, and
        after ACQUIRE_AFTER of them the search ignores it (the held line is where odometry thinks the lane is, up to 1.5 m off after a turn)."""
        self.fit = tuple(fit)

    def update(self, grey, mask=None):
        """-> fit (c0, c1, c2, half) from this frame, or None when the lines cannot be seen well enough. With a network's line mask the
        fit comes from that; the paint finder takes the frame only when the mask gives no lane."""
        if mask is not None:
            fit = self._fit(self.mask_marks(mask))
            if fit is not None:
                self.source = 'network'
                return fit
        self.source = 'paint'
        fit = self._fit(self.marks(grey))
        if fit is None:
            self.misses += 1
        return fit

    def _fit(self, p):
        """The lane through the road points p, or None."""
        acquiring = (
            self.misses >= ACQUIRE_AFTER
        )  # lost for a while: look wider around the last fit, which still says which lane
        fit = np.array(self.fit if self.fit is not None else (0.0, 0.0, 0.0, self.half))
        prior = fit.copy()
        # how strongly each of c0, c1, c2, half is held to the last fit: curvature and width change slowly
        hold = np.array([0.3, 20.0, 2000.0, 60.0])
        good = None
        for reach, gate in ACQUIRE_GATES if acquiring else GATES:
            q = p[p[:, 0] <= reach]
            if len(q) == 0:
                continue
            x, y = q[:, 0], q[:, 1]
            off = y - (fit[0] + fit[1] * x + fit[2] * x * x)
            side = np.where(np.abs(off - fit[3]) < gate, 1.0, np.where(np.abs(off + fit[3]) < gate, -1.0, 0.0))
            m = side != 0
            if m.sum() < 6 or np.ptp(x[m]) < 3.0:
                continue
            a = np.c_[np.ones(m.sum()), x[m], x[m] * x[m], side[m]]
            res = np.abs(y[m] - a @ fit)
            w = 1.0 / np.maximum(1.0, res / 0.15)  # Huber weights against stray marks
            lhs = (a * w[:, None]).T @ a + np.diag(hold)
            fit = np.linalg.solve(lhs, (a * w[:, None]).T @ y[m] + hold * prior)
            good = (int(m.sum()), float(np.ptp(x[m])))
        if (
            good is None
            or good[0] < 12
            or good[1] < 6.0
            or not self.half - HALF_BELOW_M < fit[3] < self.half + HALF_ABOVE_M
        ):
            return None
        self.misses = 0
        self.fit = tuple(float(v) for v in fit)
        return self.fit


def centre_y(fit, x):
    return fit[0] + fit[1] * x + fit[2] * x * x


LANE_HOLD_S = 1.0  # steer on the last good lane this long; after that there is no lane to follow


def steering(fit, fit_age_s, speed_mps):
    """-> steering angle from the last good lane, or None when it is missing or too old (the caller must stop)."""
    if fit is None or not 0.0 <= fit_age_s <= LANE_HOLD_S:
        return None
    return pure_pursuit(fit, speed_mps)


def lane_for(lane, image_stamp):
    """The fit to judge an image's detections with: lane = (fit, stamp) of the last lane seen, or None.

    It may be NEWER than the detections: the lane of the next frame is published before their model has run."""
    return lane[0] if lane is not None and abs(image_stamp - lane[1]) <= LANE_HOLD_S else None


def pure_pursuit(fit, speed_mps, wheelbase=WHEELBASE_M):
    """Steering angle (rad, left positive, as in AckermannDrive) towards the lane centre a short way ahead."""
    reach = min(max(1.5 * speed_mps, 7.0), 12.0)
    y = centre_y(fit, reach)
    angle = np.arctan2(2.0 * wheelbase * y, reach * reach + y * y)
    return float(min(max(angle, -MAX_STEER_RAD), MAX_STEER_RAD))
