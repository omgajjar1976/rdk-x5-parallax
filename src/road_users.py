"""Who is on the road and where, from the detections of one image after another. Pure (no ROS).

Planner (planner_logic) builds on this: what is here is perception bookkeeping, what the car does about it is there.

People and cyclists are watched across the WHOLE camera view: one moving towards the lane that can get there before
the car does counts as in the lane already; one standing or walking away beside it does not (that would stall the car).
Once someone has been through the lane and left it, the car drives on although they are still in view; they count again
only after coming back (or the moment they are in the lane). Someone just beside the lane who has NOT been through it is
reported as `beside`, since they may step in.
An object in the lane with no distance is never ignored: predict, else estimate from box height, else treat it as at the
bumper."""

import math
from collections import namedtuple

from car import BUMPER_M, CAM_FORWARD_M, CAM_LEFT_M

Obj = namedtuple('Obj', 'cls box z')  # box = (x, y, w, h) px in the left image; z = planar depth from camera

IMPLIED_MIN_M = 0.10  # a distance at which the whole box would be smaller than this in real life is a stereo mismatch, not a near object
ABOVE_ROAD_SLOPE = (
    0.1  # a box that ends this far above the horizon (rows per fy: a 10 % slope up) hangs in the air: no road user
)
LANE_SEEN_M = 25.0  # the lane is fitted this far; beyond it the bend is not extrapolated
HALF_LANE_M = 1.4  # corridor half width around the camera axis (next lane centre is 5.5 m away)
# both spellings: D-Robotics' label file says 'motorbike', other label sets 'motorcycle'
TWO_WHEELERS = ('bicycle', 'motorbike', 'motorcycle')
MIN_HEIGHT_M = {'person': 1.0, 'car': 1.2, 'truck': 2.0, 'bus': 2.5, **{cls: 1.0 for cls in TWO_WHEELERS}}
# own bonnet as the camera sees it (measured in the sim); a real rig needs its own rectangle
BONNET = (92, 287, 478, 65)
PREDICT_S = 0.3
VEHICLES = ('car', 'truck', 'bus')
# a track continues only with its own KIND: the detector swaps these among themselves, never a person for a car
KIND = {**{cls: 'vehicle' for cls in VEHICLES}, **{cls: 'two-wheeler' for cls in TWO_WHEELERS}}
# second distance for vehicles, from where the box meets a FLAT road (needs the camera's height; level camera assumed):
# shortcut: slopes, speed bumps and a tilted camera break it; tune and test before trusting it outside the simulator
FOOT_HIDDEN_PX = 3  # a box bottom this close to the bonnet's top line (or lower) may not be the tyre line
HORIZON_MIN_PX = 3  # too close to the horizon row to say anything
ROAD_MIN_RATIO = 0.5  # a road distance under half the stereo one is not believed
TWIN_IOU = 0.6  # two vehicle boxes overlapping this much are one vehicle reported twice
PERSON_MAX_M = 2.0  # tallest plausible: bounds how FAR a person with a given box height can be
LOST_HOLD_S = 0.5  # a lane object missing from a result or two is still there
# distance far out is noisy (1-2 px of disparity; 15-60 % errors seen live), so one reading never decides:
# a VEHICLE with someone or something nearer over its box: the stereo inside the box may be measuring that instead. The
# reading is used now (never farther than it says) but not remembered, or the size cap and the standing hold keep it.
COVER_SHARE = 0.15  # of the vehicle's box overlapped (contaminated readings seen from 26 %; clean at 9 %)
COVER_LOWER = 0.15  # the other box ends this much (of the vehicle's height, at least 4 px) lower: it is nearer
DIST_WINDOW_S = 1.0  # readings of one object, corrected for the car's travel
DIST_QUANTILE = 0.25  # the nearer side when they disagree (fewer than 5 readings: the nearest)
NEAR_NOW_GAP_M = 5.0  # a reading this close is acted on at once
STANDING_MPS = 0.3  # car standing + object's box unchanged: its distance may not grow
SAME_BOX_SHIFT, SAME_BOX_SCALE = 0.25, 0.15  # of box width (>= 4 px) sideways; of box height
SAME_BOX_WIDTH = 0.2  # of box width (>= 3 px): a box that was partly hidden is not the same box
SIZE_WINDOW_S, SIZE_TOL = 3.0, 1.15  # distance x box height is constant for one object: it caps over-reads
SIZE_RANK = 2  # the third smallest of those products: two low spikes cannot set it
# something passing behind can stretch a box upwards for a few results (seen live, 22 -> 39 px): the size cap uses the
# newest height only up to SIZE_JUMP x the median of the last SIZE_HEIGHTS, so a sudden tall box cannot pull an object
# closer, while the normal growth of a box we approach still passes (a plain median lagged it and read too far up close)
SIZE_HEIGHTS, SIZE_JUMP = 5, 1.10
# ...and one vehicle keeps its SHAPE: taller without wider (something behind merged into the box) does not mean nearer.
# Only limits this size cap, never a stereo reading. 1.10 and 1.15 read a few logged ticks too far, 1.20 none.
SHAPE_JUMP = 1.20
# Is it moving? Position = our travel + its distance from the box HEIGHT (steadier than stereo far out); speed = the
# MOVE_PCTL-th percentile of the slopes over MOVE_WINDOW_S: low, so only a clear motion counts. On 19 logged drives up
# to a parked car this read above MOVE_ON_MPS in 0.7 % of results, never for longer than 0.2 s (stereo slopes: 37 %).
MOVE_WINDOW_S, MOVE_MIN_SPAN_S, MOVE_MIN_SIGHTINGS, MOVE_PCTL = 2.0, 1.5, 8, 15
MOVE_ON_MPS, MOVE_OFF_MPS, MOVE_CONFIRM_S = 1.5, 1.0, 0.5
MOVE_MIN_BOX_PX = 22  # lower boxes (cars beyond ~19 m): one pixel is too big a step; parked cars "moved" there
# sideways motion of vulnerable road users (straight road only: no correction for the car turning)
TRACKED = ('person', 'bicycle')
# someone beside the lane who has NOT crossed it may step in at any moment, moving or not: SLOW towards them and pass at
# walking pace (no waiting for ever). Who has crossed is ignored. Nobody can stop for a dive from right beside the car.
CAUTION_SIDE_M = 3.0  # their nearer edge this close to the camera axis (the car is 1.07 wide to each side)
WINDOW_S, MIN_SPAN_S, MIN_SIGHTINGS = 0.8, 0.29, 4
RETURN_M = 1.0  # who has crossed counts again after coming this far back (0.6 m steps read as 0.73 m)
MIN_LATERAL_MPS = 0.5  # slower than this = standing
HORIZON_S, HORIZON_EXTRA_S = 3.0, 1.0  # look ahead: time until the car gets there + 1 s, at most 3 s


def _overlap(a, b):
    w = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    return w * max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))


def is_bonnet(box):
    """Starts no higher than the bonnet's top and covers most of it. A real car in front reaches higher."""
    return box[1] >= BONNET[1] - 10 and _overlap(box, BONNET) > 0.5 * BONNET[2] * BONNET[3]


class _Found:
    """What one result puts on the road, collected object by object."""

    def __init__(self):
        self.seen, self.moving, self.beside = [], [], []  # in our lane (or about to be), beside it
        self.speeds = []  # beside seen: the speed of a moving vehicle, m/s (0: not seen to move)
        self.measured, self.why = [], []  # measured distances; reason for each lane entry
        self.used, self.crossing = set(), 0  # tracks taken; how many are on course to enter the lane

    def add(self, cls, box, z, moving, why, speed=0.0):
        self.seen.append((cls, box, z))
        self.moving.append(moving)
        self.speeds.append(speed if moving else 0.0)
        self.why.append(why)


class RoadUsers:
    def __init__(self, fx, fy, cx, img_h, cruise_mps, cam_height_m=0.0, cy=None):
        self.fx, self.fy, self.cx, self.img_h, self.cruise = fx, fy, cx, img_h, cruise_mps
        self.cam_height, self.cy = cam_height_m, img_h / 2 if cy is None else cy  # height 0 = road distance off
        self.seen = []  # [(cls, box, z)] in the lane, z resolved
        self.moving = []  # beside self.seen: True = a vehicle seen to be moving
        self.lead_speed = []  # beside self.seen: that vehicle's speed over the ground (m/s, a low estimate), 0 if not moving
        self.beside = []  # distances of people beside the lane who have not crossed (see CAUTION_)
        self.memory = []  # [(cls, box, z, stamp)] measured distances, for prediction
        self.speed = cruise_mps  # last command
        self.tracks = []  # per object: {'s': [(stamp, bearing, z)], 'box', 'was_in': lane, 'far': m, 'held'}
        self.crossing = 0  # how many of the newest result are on course to enter the lane
        self.nearest = None
        self.lane = None  # lane fit (lane_geom) while the car follows it; None: the way ahead is straight
        self.path = None  # through a junction: the held path ahead [(x forward, y left)], used instead of the lane (a parabola is not a turn)
        self.odo = []  # [(t, distance travelled, speed)] from the speedometer

    def odometry(self, t, speed):
        """A speedometer reading (m/s) at time t."""
        if self.odo and t <= self.odo[-1][0]:
            return
        gone = self.odo[-1][1] + (speed + self.odo[-1][2]) / 2 * (t - self.odo[-1][0]) if self.odo else 0.0
        self.odo = [s for s in self.odo if t - s[0] <= 3.0] + [(t, gone, speed)]

    def _gone(self, t):
        for (t0, s0, _), (t1, s1, _) in zip(self.odo, self.odo[1:]):
            if t0 <= t <= t1:
                return s0 + (s1 - s0) * (t - t0) / (t1 - t0)
        t0, s0, v = self.odo[0] if t < self.odo[0][0] else self.odo[-1]
        return s0 + v * (t - t0)

    def _travel(self, since, until):
        """Metres the car covered between two times."""
        return self._gone(until) - self._gone(since) if self.odo else self.speed * (until - since)

    def _lane_right(self, z):
        """How far right of the camera axis the middle of our path is, z metres ahead of the camera."""
        if self.path:
            return CAM_LEFT_M - self._path_left(max(z + CAM_FORWARD_M, 0.0))
        if self.lane is None:
            return 0.0
        x = min(max(z + CAM_FORWARD_M, 0.0), LANE_SEEN_M)
        return CAM_LEFT_M - (self.lane[0] + self.lane[1] * x + self.lane[2] * x * x)

    def _path_left(self, x):
        """How far left of the car's axis the held path is, x metres ahead: where it first reaches x; past the furthest it reaches (a turn of 90
        degrees goes no further forward) as at that furthest point."""
        path = self.path
        if x <= path[0][0]:
            return path[0][1]
        for (ax, ay), (bx, by) in zip(path, path[1:]):
            if ax <= x <= bx and bx > ax:
                return ay + (by - ay) * (x - ax) / (bx - ax)
        return max(path, key=lambda p: p[0])[1]

    def _sides(self, box, z):
        shift = self._lane_right(z)
        return ((u - self.cx) * z / self.fx - shift for u in (box[0], box[0] + box[2]))  # metres right of our path

    def _in_lane(self, box, z):
        left, right = self._sides(box, z)
        return left < HALF_LANE_M and right > -HALF_LANE_M

    def _edge_off_axis(self, box, z):
        left, right = self._sides(box, z)
        return max(left, -right, 0.0)

    @staticmethod
    def _covered(o, others):
        x, y, w, h = o.box
        return any(
            b is not o
            and not is_bonnet(b.box)
            and _overlap(o.box, b.box) > COVER_SHARE * w * h
            and b.box[1] + b.box[3] > y + h + max(COVER_LOWER * h, 4)
            for b in others
        )

    def _track(self, o, stamp, used, covered=False):
        """The track this sighting continues (or a new one). Same kind, matched by position and size in the IMAGE."""
        kind = KIND.get(o.cls, o.cls)
        bearing = (o.box[0] + o.box[2] / 2 - self.cx) / self.fx
        best = None
        for k, track in enumerate(self.tracks):
            box = track['box']
            dt = stamp - track['seen']
            if k in used or track['kind'] != kind or not 0 < dt <= 0.5:
                continue
            du = abs((o.box[0] + o.box[2] / 2) - (box[0] + box[2] / 2))
            dv = abs((o.box[1] + o.box[3] / 2) - (box[1] + box[3] / 2))
            if (
                du <= max(o.box[2], box[2], 12) + 120 * dt
                and dv <= max(o.box[3], box[3], 12)
                and 0.6 <= o.box[3] / max(box[3], 1) <= 1.67
            ):
                if best is None or du + dv < best[0]:
                    best = (du + dv, k)
        if best is None:
            self.tracks.append(
                {
                    'kind': kind,
                    's': [],
                    'size': [],
                    'boxes': [],
                    'box': o.box,
                    'was_in': False,
                    'far': 0.0,
                    'held': None,
                }
            )
            best = (0, len(self.tracks) - 1)
        used.add(best[1])
        track = self.tracks[best[1]]
        if track.get('only_covered') and not covered:  # first clear sight: nothing seen so far was this object's own
            track.update(s=[], size=[], boxes=[], held=None, shape=[])
        track['only_covered'] = covered and (not track['s'] or track.get('only_covered', False))
        track['before'] = (track['s'], track['size'], track['boxes'], track['held'], track.get('shape', []))
        track['seen'] = stamp
        track['s'] = [s for s in track['s'] if stamp - s[0] <= DIST_WINDOW_S] + [(stamp, bearing, o.z)]
        track['box'] = o.box
        track['boxes'] = [b for b in track['boxes'] if stamp - b[0] <= DIST_WINDOW_S] + [(stamp, o.box)]
        track['size'] = [s for s in track['size'] if stamp - s[0] <= SIZE_WINDOW_S] + [(stamp, o.z * max(o.box[3], 1))]
        track['shape'] = [s for s in track.get('shape', []) if stamp - s[0] <= SIZE_WINDOW_S] + [(stamp, o.box)]
        return track

    def _filtered_distance(self, track, stamp):
        """One distance for a tracked object from its recent readings (see the DIST_ constants)."""
        newest = track['s'][-1][2]
        rate = self._closing_rate(track, stamp)
        zs = sorted(z - rate * (stamp - t) for t, _, z in track['s'])  # every reading carried forward to now
        est = zs[int(DIST_QUANTILE * (len(zs) - 1))]
        if len(track['size']) >= 5:  # an object that looks no smaller has not got much farther (pairs from one image,
            sizes = sorted(k for _, k in track['size'])  # so no motion is assumed)
            recent = sorted(b[3] for _, b in track['boxes'][-SIZE_HEIGHTS:])
            height = min(track['box'][3], SIZE_JUMP * (recent[len(recent) // 2] + recent[(len(recent) - 1) // 2]) / 2)
            x, _, w, _ = track['box']
            if track['kind'] == 'vehicle' and x > 2 and x + w < 2 * self.cx - 2:  # whole width in the picture
                shapes = sorted(b[3] / max(b[2], 1) for _, b in track['shape'])
                if len(shapes) >= 8:
                    height = min(height, SHAPE_JUMP * shapes[len(shapes) // 2] * w)
            est = min(est, SIZE_TOL * sizes[SIZE_RANK] / max(height, 1))
        if newest - BUMPER_M <= NEAR_NOW_GAP_M:
            est = min(est, newest)
        speed = self.odo[-1][2] if self.odo else self.speed
        if speed >= STANDING_MPS:
            track['held'] = None
            return est
        box, held = track['box'], track['held']
        if held and not self._same_box(box, held[1]):
            held = track['held'] = None  # it moved in the image: the held distance no longer applies
        if held:
            est = min(est, held[0])  # nothing moved, so nothing got farther
            track['held'] = (est, held[1])
        elif all(self._same_box(box, b) for _, b in track['boxes']):
            track['held'] = (est, box)  # still for the whole window, so no reading in it is from before
        return est

    @staticmethod
    def _same_box(box, was):
        shift = abs((box[0] + box[2] / 2) - (was[0] + was[2] / 2))
        return (
            shift <= max(SAME_BOX_SHIFT * was[2], 4)
            and abs(box[3] / max(was[3], 1) - 1) <= SAME_BOX_SCALE
            and abs(box[2] - was[2]) <= max(SAME_BOX_WIDTH * was[2], 3)
        )

    def _closing_rate(self, track, stamp):
        """How fast the gap to this object is really closing (m/s): 0 if it drives as fast as we do, our speed if it stands.

        Median of the slopes between readings at least 0.25 s apart (a few bad readings do not move it), kept between those
        two cases. With too little history the object is assumed to stand still, which errs on the near side.
        """
        own = self.odo[-1][2] if self.odo else self.speed
        slopes = sorted(
            (z0 - z1) / (t1 - t0)
            for i, (t0, _, z0) in enumerate(track['s'])
            for t1, _, z1 in track['s'][i + 1 :]
            if t1 - t0 >= 0.25
        )
        if len(slopes) < 4:
            return max(own, 0.0)
        median = (slopes[len(slopes) // 2] + slopes[(len(slopes) - 1) // 2]) / 2
        return min(max(median, 0.0), max(own, 0.0))

    def _moving(self, track, box, z, stamp):
        """True once this vehicle has been seen to move for MOVE_CONFIRM_S; False again as soon as it may be standing."""
        x, y, w, h = box
        whole = (
            h >= MOVE_MIN_BOX_PX and x > 2 and x + w < 2 * self.cx - 2 and y + h < self.img_h - 2
        )  # else the height says too little
        if whole:
            track['world'] = [s for s in track.get('world', []) if stamp - s[0] <= MOVE_WINDOW_S] + [
                (stamp, self._gone(stamp) if self.odo else 0.0, z, max(h, 1))
            ]
        hist = track.get('world', [])
        speed = None
        if whole and len(hist) >= MOVE_MIN_SIGHTINGS and stamp - hist[0][0] >= MOVE_MIN_SPAN_S:
            sizes = sorted(s[2] * s[3] for s in hist)
            k = sizes[len(sizes) // 2]  # distance x box height of this object
            at = [(t, gone + k / h_) for t, gone, _, h_ in hist]
            slopes = sorted(
                (b - a) / (t1 - t0) for i, (t0, a) in enumerate(at) for t1, b in at[i + 1 :] if t1 - t0 >= 0.5
            )
            if len(slopes) >= MOVE_MIN_SIGHTINGS:
                speed = slopes[int(len(slopes) * MOVE_PCTL / 100)]
                track['speed'] = max(speed, 0.0)
        if track.get('move'):  # once confirmed it stays until it may be standing again
            if speed is None or speed < MOVE_OFF_MPS:
                track['move'] = False
                track.pop('move_since', None)
        elif speed is not None and speed > MOVE_ON_MPS:  # to be confirmed: above MOVE_ON_MPS all the way
            track['move'] = stamp - track.setdefault('move_since', stamp) >= MOVE_CONFIRM_S
        else:
            track.pop('move_since', None)
        return track.get('move', False)

    def _lateral_speed(self, track, stamp):
        """(x, vx) metres right of the camera axis and m/s for a tracked person; None until reliable.

        Position comes from the image column (steady), times ONE distance for the whole window corrected for the car's own
        travel, so jitter in the distance reading cannot fake sideways motion.
        """
        tr = [s for s in track['s'] if stamp - s[0] <= WINDOW_S]
        if len(tr) < MIN_SIGHTINGS or stamp - tr[0][0] < MIN_SPAN_S:
            return None
        now_z = sorted(z - self._travel(t, stamp) for t, _, z in tr)
        now_z = (now_z[len(now_z) // 2] + now_z[(len(now_z) - 1) // 2]) / 2  # median distance, referred to now
        ts = [t - stamp for t, _, _ in tr]
        ds = [now_z + self._travel(t, stamp) for t, _, _ in tr]
        xs = [b * d - self._lane_right(d) for (_, b, _), d in zip(tr, ds)]
        mt, mx = sum(ts) / len(ts), sum(xs) / len(xs)
        vx = sum((t - mt) * (x - mx) for t, x in zip(ts, xs)) / sum((t - mt) ** 2 for t in ts)
        return mx - vx * mt, vx

    def _on_course(self, o, z, motion):
        """Outside the lane now, but moving towards it fast enough to be in it when the car gets there."""
        x, vx = motion
        if x * vx >= 0 or abs(vx) < MIN_LATERAL_MPS:
            return False
        half_width = o.box[2] * z / self.fx / 2
        to_go = max(abs(x) - half_width - HALF_LANE_M, 0.0)
        car = self._intended_speed()
        horizon = min(max(z - BUMPER_M, 0.0) / max(car, 1.0) + HORIZON_EXTRA_S, HORIZON_S)
        return to_go <= abs(vx) * horizon

    @staticmethod
    def _cleared(track, x):
        """True while someone who has been through the lane has not come RETURN_M back from the farthest point since."""
        if not track['was_in']:
            return False
        track['far'] = max(track['far'], abs(x))
        if track['far'] - abs(x) >= RETURN_M:
            track['was_in'], track['far'] = False, 0.0
        return track['was_in']

    def _road_checked(self, o):
        """The same object with the NEARER of stereo and road-contact distance (stereo reading long is the dangerous side)."""
        foot = o.box[1] + o.box[3]
        if (
            not self.cam_height
            or o.cls not in VEHICLES
            or not (math.isfinite(o.z) and o.z > 0)
            or foot >= min(BONNET[1], self.img_h) - FOOT_HIDDEN_PX
            or foot - self.cy < HORIZON_MIN_PX
        ):
            return o
        road = self.fy * self.cam_height / (foot - self.cy)
        return o._replace(z=road) if ROAD_MIN_RATIO * o.z <= road < o.z else o

    def _distance(self, o, stamp):
        """(distance, cut_off) for any road user, in the lane or not."""
        if math.isfinite(o.z) and o.z > 0:
            return o.z, False
        for cls, box, z, t in self.memory:  # 1: seen with a distance just now
            inter = _overlap(o.box, box)
            union = o.box[2] * o.box[3] + box[2] * box[3] - inter
            if cls == o.cls and stamp - t <= PREDICT_S and inter > 0.3 * union:
                return z - self._travel(t, stamp), False
        z = self.fy * MIN_HEIGHT_M[o.cls] / max(o.box[3], 1)  # 2: box height, smallest plausible object
        return z, o.box[1] + o.box[3] >= self.img_h - 2  # 3: cut off by the image edge -> height useless

    @staticmethod
    def _merge_twins(objs):
        """The detector can report one vehicle twice (car AND truck); with two tracks the spare one can take over another
        car's history. Keeps one, with the nearer distance if they have one."""
        kept = []
        for o in objs:
            for i, other in enumerate(kept):
                both = _overlap(o.box, other.box)
                either = o.box[2] * o.box[3] + other.box[2] * other.box[3] - both
                if o.cls in VEHICLES and other.cls in VEHICLES and both > TWIN_IOU * either:
                    if math.isfinite(o.z) and o.z > 0 and not (math.isfinite(other.z) and 0 < other.z <= o.z):
                        kept[i] = o
                    break
            else:
                kept.append(o)
        return kept

    def _intended_speed(self):
        """The speed to be safe for: the command (cruise if stopped, as if about to drive), or the real one if higher."""
        return max(self.speed if self.speed > 0 else self.cruise, self.odo[-1][2] if self.odo else 0.0)

    def sense(self, objs, stamp):
        """Take in the detections of the image taken at `stamp`: fills seen, moving, beside, nearest, crossing."""
        found = _Found()
        self.tracks = [tr for tr in self.tracks if stamp - tr['seen'] <= 0.5]
        merged = self._merge_twins([self._believable(o) for o in objs])
        for o in merged:
            if (
                o.cls in MIN_HEIGHT_M
                and not is_bonnet(o.box)
                and o.box[1] + o.box[3] >= self.cy - ABOVE_ROAD_SLOPE * self.fy
            ):
                self._place(o, merged, stamp, found)
        self._carry_missed(stamp, found)
        self.beside, self.crossing = found.beside, found.crossing
        self.nearest = (
            min(found.why)[1:] if found.why else None
        )  # (class, box, measured z, why) behind the gap, for the logs
        self.memory = [m for m in self.memory if stamp - m[3] <= PREDICT_S] + found.measured
        self.seen, self.moving, self.lead_speed = found.seen, found.moving, found.speeds

    def _believable(self, o):
        """The same object, without its distance when that cannot be: a few pixels read as near would be a thing a few cm big."""
        if math.isfinite(o.z) and o.z > 0 and max(o.box[2], o.box[3]) * o.z / self.fy < IMPLIED_MIN_M:
            return o._replace(z=math.nan)
        return o

    def _place(self, o, others, stamp, found):
        """One road user: how far, and whether it is in our lane, about to be, beside it, or none of our business."""
        covered = o.cls in VEHICLES and self._covered(o, others)
        o = self._road_checked(o)
        z, cut_off = self._distance(o, stamp)
        has_z = math.isfinite(o.z) and o.z > 0
        if has_z and o.cls == 'person':  # a reading that jumps long cannot beat the box height
            o = o._replace(z=min(o.z, self.fy * PERSON_MAX_M / max(o.box[3], 1)))
            z = min(z, o.z)
        track, motion = None, None
        if has_z:
            if not covered:
                found.measured.append((o.cls, o.box, o.z, stamp))
            track = self._track(o, stamp, found.used, covered)
            z = self._filtered_distance(track, stamp)
            if covered:
                z = min(z, o.z)
            motion = self._lateral_speed(track, stamp) if o.cls in TRACKED else None
        if track:
            track['lane'] = track['beside'] = None
        # WHERE it is (lane or not) needs this box with a distance from the same moment: the cautious filtered distance
        # lags behind a car pulling away, and an old 2 m with today's box put an overtaking car into our lane
        here = z
        if track:
            recent = sorted(s[2] for s in track['s'][-3:])
            here = max(z, recent[len(recent) // 2])
            if covered and not track['only_covered']:  # used for this result only
                track['s'], track['size'], track['boxes'], track['held'], track['shape'] = track['before']
        goes = bool(track) and not covered and o.cls in VEHICLES and self._moving(track, o.box, o.z, stamp)
        box = [int(v) for v in o.box]
        if self._in_lane(o.box, here):
            at = BUMPER_M if cut_off else z  # no usable distance -> as if at the bumper
            found.add(
                o.cls,
                o.box,
                at,
                goes,
                (at, o.cls, box, round(o.z, 2) if has_z else None, 'in lane'),
                track.get('speed', 0.0) if track else 0.0,
            )
            if track:
                track['lane'] = (o.cls, o.box, z, stamp)
                track['was_in'], track['far'] = True, 0.0
        elif motion and not self._cleared(track, motion[0]) and self._on_course(o, here, motion):
            found.crossing += 1
            found.add(o.cls, o.box, z, False, (z, o.cls, box, round(o.z, 2), 'on course'))
            track['lane'] = (o.cls, o.box, z, stamp)
        elif track and o.cls in TRACKED and self._edge_off_axis(o.box, here) < CAUTION_SIDE_M:
            x = motion[0] if motion else (o.box[0] + o.box[2] / 2 - self.cx) / self.fx * here - self._lane_right(here)
            if not self._cleared(track, x):
                found.beside.append(z)
                track['beside'] = (z, stamp)

    def _carry_missed(self, stamp, found):
        """In the lane (or waiting beside it) a moment ago and not in this result: still there."""
        for k, track in enumerate(self.tracks):
            lane = track.get('lane')
            if k not in found.used and lane and stamp - lane[3] <= LOST_HOLD_S:
                cls, box, z, then = lane
                z -= self._travel(then, stamp)
                found.add(cls, box, z, False, (z, cls, [int(v) for v in box], None, 'missed, carried'))
            waiting = track.get('beside')
            if k not in found.used and waiting and stamp - waiting[1] <= LOST_HOLD_S:
                found.beside.append(waiting[0] - self._travel(waiting[1], stamp))
