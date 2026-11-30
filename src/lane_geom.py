"""Lane from painted lines in the left camera image, and the steering that follows it. Pure (no ROS).

Car frame: x forward from the rear axle, y to the left, metres. The road is taken to be flat and the camera level.
Lane model: centre y(x) = c0 + c1 x + c2 x^2, its two lines at y(x) +/- half.

  image -> top-view of the road ahead -> thin bright marks (a top-hat drops anything wider, such as crossing stripes)
  -> points matched to the two lines predicted by the last fit, nearest rows first, so a curve is followed outwards
"""
import cv2
import numpy as np

HALF_M = 2.69                       # half lane width the tracker starts from
X_MIN, X_MAX, X_STEP = 7.0, 25.0, 0.25          # nearer than 7 m the bonnet hides the road
Y_MAX, Y_STEP = 10.0, 0.05
MARK_M = 0.6                        # marks narrower than this are lane lines
CONTRAST = 40                       # grey levels above the road around a mark
WHEELBASE_M = 2.995                 # Webots BmwX5
MAX_STEER_RAD = 0.5


class LaneTracker:
    def __init__(self, fx, fy, cx, cy, cam_height_m, cam_forward_m, cam_left_m=0.0):
        self.xs = np.arange(X_MIN, X_MAX + 1e-6, X_STEP)
        self.ys = np.arange(Y_MAX, -Y_MAX - 1e-6, -Y_STEP)          # column 0 is the leftmost
        z = (self.xs - cam_forward_m)[:, None]
        self.map_u = (cx - fx * (self.ys[None, :] - cam_left_m) / z).astype(np.float32)
        self.map_v = np.repeat((cy + fy * cam_height_m / z).astype(np.float32), len(self.ys), 1)
        self.kernel = np.ones((1, int(MARK_M / Y_STEP) | 1), np.uint8)
        self.fit = None             # (c0, c1, c2, half)

    def marks(self, grey):
        """-> (N, 2) array of (x, y) road points on thin bright marks."""
        top = cv2.remap(grey, self.map_u, self.map_v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        ridge = cv2.morphologyEx(top, cv2.MORPH_TOPHAT, self.kernel)
        on = np.zeros((top.shape[0], top.shape[1] + 2), np.int8)
        on[:, 1:-1] = ridge > CONTRAST
        step = np.diff(on, axis=1)
        r, start = np.nonzero(step == 1)
        _, end = np.nonzero(step == -1)                              # same order: runs do not cross rows
        keep = (end - start) * Y_STEP <= MARK_M
        mid = (start[keep] + end[keep] - 1) / 2.0
        return np.c_[self.xs[r[keep]], Y_MAX - mid * Y_STEP]

    def update(self, grey):
        """-> fit (c0, c1, c2, half) from this frame, or None when the lines cannot be seen well enough."""
        p = self.marks(grey)
        fit = np.array(self.fit if self.fit is not None else (0.0, 0.0, 0.0, HALF_M))
        prior = fit.copy()
        # how strongly each of c0, c1, c2, half is held to the last fit: curvature and width change slowly
        hold = np.array([0.3, 20.0, 2000.0, 60.0])
        good = None
        for reach, gate in ((11.0, 1.1), (14.0, 0.9), (18.0, 0.7), (X_MAX, 0.6), (X_MAX, 0.4)):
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
            w = 1.0 / np.maximum(1.0, res / 0.15)                    # Huber weights against stray marks
            lhs = (a * w[:, None]).T @ a + np.diag(hold)
            fit = np.linalg.solve(lhs, (a * w[:, None]).T @ y[m] + hold * prior)
            good = (int(m.sum()), float(np.ptp(x[m])))
        if good is None or good[0] < 12 or good[1] < 6.0 or not 2.0 < fit[3] < 3.4:
            return None
        self.fit = tuple(float(v) for v in fit)
        return self.fit


def centre_y(fit, x):
    return fit[0] + fit[1] * x + fit[2] * x * x


LANE_HOLD_S = 1.0                   # steer on the last good lane this long; after that there is no lane to follow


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
