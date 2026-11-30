"""Pure decision logic for the planner and safety nodes (no ROS): the decision flow in docs/stage2.

States: DRIVE, SLOW, STOP_WAIT, FAULT (the safety node's e-stop is above them all). FAULT: no new result for 0.3 s, its
image older than 0.5 s, or no speedometer -> brake; leaving it takes 3 healthy results. Then by what is in the lane:
- a person or cyclist (in it, or about to be) inside the stopping distance FROM CRUISE SPEED -> brake and WAIT: the car
  never creeps towards them, and waits CLEAR_HOLD_S after they have gone.
- anything else inside the stopping distance at the speed the car has NOW -> brake; once slower it follows again.
- a vehicle seen to be MOVING is followed FOLLOW_GAP_S behind (the emergency brake above still treats it as standing);
- something else ahead that gentle braking can handle -> SLOW: the command falls at most 2.0 m/s^2 and stands about 3.5 m short.
  The command rises 2.5 m/s^2 on an open road, down to 1.0 the nearer the closest thing in the lane is. Standing, it drives on after the gap has grown 0.8 m, or is 5 m or more, for 1.0 s.
Else cruise. So where the car ends behind a standing vehicle does not depend on where one brake happened to fall.
An object in the lane with no distance is never ignored: predict, else estimate from box height, else brake.
People and cyclists are watched across the WHOLE camera view: one moving towards the lane that can get there before
the car does counts as in the lane already; one standing or walking away beside it does not (that would stall the car).
Once someone has been through the lane and left it, the car drives on although they are still in view; they count again
only after coming back (or the moment they are in the lane). Someone just beside the lane who has NOT been through it is
passed at walking pace (reason 'caution'), since they may step in.
All times are simulator seconds, all distances metres. Own speed comes from the car's speedometer (odometry());
without one the last commanded speed stands in, which is wrong while the car is still speeding up or slowing down.
"""
import math
from collections import namedtuple

Obj = namedtuple('Obj', 'cls box z')            # box = (x, y, w, h) px in the left image; z = planar depth from camera
Decision = namedtuple('Decision', 'speed reason gap')   # gap = front bumper to the nearest object in the lane

BUMPER_M = 2.13            # Webots BmwX5: front end 3.85 m, left camera 1.72 m from the car origin
CAM_FORWARD_M, CAM_LEFT_M = 1.72, 0.04    # left camera from the rear axle: places a detection on the lane fit
LANE_SEEN_M = 25.0         # the lane is fitted this far; beyond it the bend is not extrapolated
HALF_LANE_M = 1.4          # corridor half width around the camera axis (next lane centre is 5.5 m away)
MIN_HEIGHT_M = {'person': 1.0, 'bicycle': 1.0, 'motorcycle': 1.0, 'car': 1.2, 'truck': 2.0, 'bus': 2.5}
# own bonnet as the camera sees it (measured in the sim); a real rig needs its own rectangle
BONNET = (92, 287, 478, 65)
STALE_S = 0.3              # silence: no new result / no new planner command
MAX_AGE_S = 0.5            # the image behind the current result (travel since the image is subtracted from the gap)
REACT_S, DECEL_MPS2, GAP_MIN_M = 0.5, 3.5, 3.0   # DECEL is cautious: measured 4.0 m/s^2 from 20 km/h in the sim
# state machine: DRIVE, SLOW, STOP_WAIT, FAULT (the e-stop sits above all of them in the safety node)
GENTLE_MPS2 = 2.0              # SLOW lowers the speed command at most this fast
# the command rises faster the more free road there is: ACCEL_MIN up to where slowing would start for cruise speed, then
# linearly to ACCEL_MAX at ACCEL_SPAN_M farther (and on an empty road)
ACCEL_MIN_MPS2, ACCEL_MAX_MPS2, ACCEL_SPAN_M = 1.0, 2.5, 15.0
STOP_AT_M = 3.5                # gentle braking aims to stand here: 0.5 m outside the hard backstop, or noise makes it chatter
GENTLE_DELAY_S = 0.8           # the gentle plan allows for a car that lags its command, so it stays clear of the backstop
RECOVER_RESULTS = 3            # healthy results in a row needed to leave FAULT
RESTART_GROW_M = 0.8           # standing close: drive on only after the gap has grown this much, for CLEAR_HOLD_S
ROOM_ENOUGH_M = 5.0            # ...or at least this much room for CLEAR_HOLD_S: else a distance held while standing traps it
STANDING_V = 0.1               # speedometer below this = standing
CLEAR_HOLD_S = 1.0
PREDICT_S = 0.3
VEHICLES = ('car', 'truck', 'bus')
# a track continues only with its own KIND: the detector swaps these among themselves, never a person for a car
KIND = {'car': 'vehicle', 'truck': 'vehicle', 'bus': 'vehicle', 'bicycle': 'two-wheeler', 'motorcycle': 'two-wheeler'}
# second distance for vehicles, from where the box meets a FLAT road (needs the camera's height; level camera assumed):
# shortcut: slopes, speed bumps and a tilted camera break it; tune and test before trusting it outside the simulator
FOOT_HIDDEN_PX = 3             # a box bottom this close to the bonnet's top line (or lower) may not be the tyre line
HORIZON_MIN_PX = 3             # too close to the horizon row to say anything
ROAD_MIN_RATIO = 0.5           # a road distance under half the stereo one is not believed
TWIN_IOU = 0.6                 # two vehicle boxes overlapping this much are one vehicle reported twice
WAIT_FOR = ('person', 'bicycle', 'motorcycle')   # stop and wait for these, never creep up to them
PERSON_MAX_M = 2.0             # tallest plausible: bounds how FAR a person with a given box height can be
WAIT_RELEASE = 1.5             # stopped for a person: keep waiting until they are out of the lane or 1.5 x farther
LOST_HOLD_S = 0.5              # a lane object missing from a result or two is still there
HARD_RELEASE_M = 0.5           # hysteresis on the emergency brake for vehicles
CRAWL_MPS, RESTART_MPS = 0.25, 0.5   # follow: stand below CRAWL; from standstill wait until RESTART is possible
# distance far out is noisy (1-2 px of disparity; 15-60 % errors seen live), so one reading never decides:
# a VEHICLE with someone or something nearer over its box: the stereo inside the box may be measuring that instead. The
# reading is used now (never farther than it says) but not remembered, or the size cap and the standing hold keep it.
COVER_SHARE = 0.15             # of the vehicle's box overlapped (contaminated readings seen from 26 %; clean at 9 %)
COVER_LOWER = 0.15             # the other box ends this much (of the vehicle's height, at least 4 px) lower: it is nearer
DIST_WINDOW_S = 1.0            # readings of one object, corrected for the car's travel
DIST_QUANTILE = 0.25           # the nearer side when they disagree (fewer than 5 readings: the nearest)
NEAR_NOW_GAP_M = 5.0           # a reading this close is acted on at once
STANDING_MPS = 0.3             # car standing + object's box unchanged: its distance may not grow
SAME_BOX_SHIFT, SAME_BOX_SCALE = 0.25, 0.15      # of box width (>= 4 px) sideways; of box height
SAME_BOX_WIDTH = 0.2                             # of box width (>= 3 px): a box that was partly hidden is not the same box
SIZE_WINDOW_S, SIZE_TOL = 3.0, 1.15              # distance x box height is constant for one object: it caps over-reads
SIZE_RANK = 2                                    # the third smallest of those products: two low spikes cannot set it
# something passing behind can stretch a box upwards for a few results (seen live, 22 -> 39 px): the size cap uses the
# newest height only up to SIZE_JUMP x the median of the last SIZE_HEIGHTS, so a sudden tall box cannot pull an object
# closer, while the normal growth of a box we approach still passes (a plain median lagged it and read too far up close)
SIZE_HEIGHTS, SIZE_JUMP = 5, 1.10
# ...and one vehicle keeps its SHAPE: taller without wider (something behind merged into the box) does not mean nearer.
# Only limits this size cap, never a stereo reading. 1.10 and 1.15 read a few logged ticks too far, 1.20 none.
SHAPE_JUMP = 1.20
# FOLLOWING a vehicle that is seen to be moving: keep FOLLOW_GAP_S behind it instead of planning to stand behind it.
# The emergency brake does not change: it still treats every vehicle as if it stood.
FOLLOW_GAP_S = 2.0
# ...but never planned closer than the emergency distance plus this: at 10 km/h the two are the same 5.6 m, and the car
# was braking hard 31 times in 38 s (laptop). Slow following is then a little over 2 s (comfort before the number).
FOLLOW_MARGIN_M = 0.6
# Is it moving? Position = our travel + its distance from the box HEIGHT (steadier than stereo far out); speed = the
# MOVE_PCTL-th percentile of the slopes over MOVE_WINDOW_S: low, so only a clear motion counts. On 19 logged drives up
# to a parked car this read above MOVE_ON_MPS in 0.7 % of results, never for longer than 0.2 s (stereo slopes: 37 %).
MOVE_WINDOW_S, MOVE_MIN_SPAN_S, MOVE_MIN_SIGHTINGS, MOVE_PCTL = 2.0, 1.5, 8, 15
MOVE_ON_MPS, MOVE_OFF_MPS, MOVE_CONFIRM_S = 1.5, 1.0, 0.5
MOVE_MIN_BOX_PX = 22          # lower boxes (cars beyond ~19 m): one pixel is too big a step; parked cars "moved" there
# sideways motion of vulnerable road users (straight road only: no correction for the car turning)
TRACKED = ('person', 'bicycle')
# someone beside the lane who has NOT crossed it may step in at any moment, moving or not: SLOW towards them and pass at
# walking pace (no waiting for ever). Who has crossed is ignored. Nobody can stop for a dive from right beside the car.
CAUTION_SIDE_M = 3.0           # their nearer edge this close to the camera axis (the car is 1.07 wide to each side)
CAUTION_MPS = 1.5              # passing speed: stops in about 1 m
WINDOW_S, MIN_SPAN_S, MIN_SIGHTINGS = 0.8, 0.29, 4
RETURN_M = 1.0                 # who has crossed counts again after coming this far back (0.6 m steps read as 0.73 m)
MIN_LATERAL_MPS = 0.5          # slower than this = standing
HORIZON_S, HORIZON_EXTRA_S = 3.0, 1.0   # look ahead: time until the car gets there + 1 s, at most 3 s


def _overlap(a, b):
    w = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    return w * max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))


def is_bonnet(box):
    """Starts no higher than the bonnet's top and covers most of it. A real car in front reaches higher."""
    return box[1] >= BONNET[1] - 10 and _overlap(box, BONNET) > 0.5 * BONNET[2] * BONNET[3]


class Planner:
    def __init__(self, fx, fy, cx, img_h, cruise_mps, cam_height_m=0.0, cy=None):
        self.fx, self.fy, self.cx, self.img_h, self.cruise = fx, fy, cx, img_h, cruise_mps
        self.cam_height, self.cy = cam_height_m, img_h / 2 if cy is None else cy      # height 0 = road distance off
        self.stamp = None          # of the newest perception
        self.arrived = -math.inf   # when that result reached the planner
        self.seen = []             # [(cls, box, z)] in the lane, z resolved
        self.moving = []           # beside self.seen: True = a vehicle seen to be moving
        self.beside = []           # distances of people beside the lane who have not crossed (see CAUTION_)
        self.memory = []           # [(cls, box, z, stamp)] measured distances, for prediction
        self.speed = cruise_mps    # last command
        self.state = 'FAULT'       # until the first result and speed arrive
        self.last_tick = None      # time of the previous decision (for the ramps)
        self.ran = False           # has been healthy once: from then on a fault needs RECOVER_RESULTS to clear
        self.good = None           # healthy results counted since the last fault; None = no fault to recover from
        self.slow_at = -math.inf   # last time the way ahead asked for less than cruise
        self.stood, self.room_since = None, None   # gap at which it came to stand; since when there is room again
        self.last_threat = -math.inf   # last brake for a person
        self.waiting = False           # stopped for a person who is still there
        self.hard, self.last_hard = False, -math.inf   # emergency braking for a vehicle
        self.tracks = []           # per object: {'s': [(stamp, bearing, z)], 'box', 'was_in': lane, 'far': m, 'held'}
        self.crossing = 0          # how many of the newest result are on course to enter the lane
        self.nearest = None
        self.lane = None           # lane fit (lane_geom) while the car follows it; None: the way ahead is straight
        self.odo = []              # [(t, distance travelled, speed)] from the speedometer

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
        if self.lane is None:
            return 0.0
        x = min(max(z + CAM_FORWARD_M, 0.0), LANE_SEEN_M)
        return CAM_LEFT_M - (self.lane[0] + self.lane[1] * x + self.lane[2] * x * x)

    def _sides(self, box, z):
        shift = self._lane_right(z)
        return ((u - self.cx) * z / self.fx - shift for u in (box[0], box[0] + box[2]))     # metres right of our path

    def _in_lane(self, box, z):
        left, right = self._sides(box, z)
        return left < HALF_LANE_M and right > -HALF_LANE_M

    def _edge_off_axis(self, box, z):
        left, right = self._sides(box, z)
        return max(left, -right, 0.0)

    @staticmethod
    def _covered(o, others):
        x, y, w, h = o.box
        return any(b is not o and not is_bonnet(b.box) and _overlap(o.box, b.box) > COVER_SHARE * w * h
                   and b.box[1] + b.box[3] > y + h + max(COVER_LOWER * h, 4) for b in others)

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
            if du <= max(o.box[2], box[2], 12) + 120 * dt and dv <= max(o.box[3], box[3], 12) and 0.6 <= o.box[3] / max(box[3], 1) <= 1.67:
                if best is None or du + dv < best[0]:
                    best = (du + dv, k)
        if best is None:
            self.tracks.append({'kind': kind, 's': [], 'size': [], 'boxes': [], 'box': o.box, 'was_in': False, 'far': 0.0, 'held': None})
            best = (0, len(self.tracks) - 1)
        used.add(best[1])
        track = self.tracks[best[1]]
        if track.get('only_covered') and not covered:       # first clear sight: nothing seen so far was this object's own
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
        zs = sorted(z - rate * (stamp - t) for t, _, z in track['s'])     # every reading carried forward to now
        est = zs[int(DIST_QUANTILE * (len(zs) - 1))]
        if len(track['size']) >= 5:          # an object that looks no smaller has not got much farther (pairs from one image,
            sizes = sorted(k for _, k in track['size'])                                       # so no motion is assumed)
            recent = sorted(b[3] for _, b in track['boxes'][-SIZE_HEIGHTS:])
            height = min(track['box'][3], SIZE_JUMP * (recent[len(recent) // 2] + recent[(len(recent) - 1) // 2]) / 2)
            x, _, w, _ = track['box']
            if track['kind'] == 'vehicle' and x > 2 and x + w < 2 * self.cx - 2:         # whole width in the picture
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
            held = track['held'] = None                 # it moved in the image: the held distance no longer applies
        if held:
            est = min(est, held[0])                     # nothing moved, so nothing got farther
            track['held'] = (est, held[1])
        elif all(self._same_box(box, b) for _, b in track['boxes']):
            track['held'] = (est, box)                  # still for the whole window, so no reading in it is from before
        return est

    @staticmethod
    def _same_box(box, was):
        shift = abs((box[0] + box[2] / 2) - (was[0] + was[2] / 2))
        return (shift <= max(SAME_BOX_SHIFT * was[2], 4) and abs(box[3] / max(was[3], 1) - 1) <= SAME_BOX_SCALE
                and abs(box[2] - was[2]) <= max(SAME_BOX_WIDTH * was[2], 3))

    def _closing_rate(self, track, stamp):
        """How fast the gap to this object is really closing (m/s): 0 if it drives as fast as we do, our speed if it stands.

        Median of the slopes between readings at least 0.25 s apart (a few bad readings do not move it), kept between those
        two cases. With too little history the object is assumed to stand still, which errs on the near side.
        """
        own = self.odo[-1][2] if self.odo else self.speed
        slopes = sorted((z0 - z1) / (t1 - t0) for i, (t0, _, z0) in enumerate(track['s']) for t1, _, z1 in track['s'][i + 1:]
                        if t1 - t0 >= 0.25)
        if len(slopes) < 4:
            return max(own, 0.0)
        median = (slopes[len(slopes) // 2] + slopes[(len(slopes) - 1) // 2]) / 2
        return min(max(median, 0.0), max(own, 0.0))

    def _moving(self, track, box, z, stamp):
        """True once this vehicle has been seen to move for MOVE_CONFIRM_S; False again as soon as it may be standing."""
        x, y, w, h = box
        whole = h >= MOVE_MIN_BOX_PX and x > 2 and x + w < 2 * self.cx - 2 and y + h < self.img_h - 2   # else the height says too little
        if whole:
            track['world'] = [s for s in track.get('world', []) if stamp - s[0] <= MOVE_WINDOW_S] + [(stamp, self._gone(stamp) if self.odo else 0.0, z, max(h, 1))]
        hist = track.get('world', [])
        speed = None
        if whole and len(hist) >= MOVE_MIN_SIGHTINGS and stamp - hist[0][0] >= MOVE_MIN_SPAN_S:
            sizes = sorted(s[2] * s[3] for s in hist)
            k = sizes[len(sizes) // 2]                                      # distance x box height of this object
            at = [(t, gone + k / h_) for t, gone, _, h_ in hist]
            slopes = sorted((b - a) / (t1 - t0) for i, (t0, a) in enumerate(at) for t1, b in at[i + 1:] if t1 - t0 >= 0.5)
            if len(slopes) >= MOVE_MIN_SIGHTINGS:
                speed = slopes[int(len(slopes) * MOVE_PCTL / 100)]
        if track.get('move'):                       # once confirmed it stays until it may be standing again
            if speed is None or speed < MOVE_OFF_MPS:
                track['move'] = False
                track.pop('move_since', None)
        elif speed is not None and speed > MOVE_ON_MPS:   # to be confirmed: above MOVE_ON_MPS all the way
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
        now_z = (now_z[len(now_z) // 2] + now_z[(len(now_z) - 1) // 2]) / 2        # median distance, referred to now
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
        if (not self.cam_height or o.cls not in VEHICLES or not (math.isfinite(o.z) and o.z > 0)
                or foot >= min(BONNET[1], self.img_h) - FOOT_HIDDEN_PX or foot - self.cy < HORIZON_MIN_PX):
            return o
        road = self.fy * self.cam_height / (foot - self.cy)
        return o._replace(z=road) if ROAD_MIN_RATIO * o.z <= road < o.z else o

    def _distance(self, o, stamp):
        """(distance, cut_off) for any road user, in the lane or not."""
        if math.isfinite(o.z) and o.z > 0:
            return o.z, False
        for cls, box, z, t in self.memory:                      # 1: seen with a distance just now
            inter = _overlap(o.box, box)
            union = o.box[2] * o.box[3] + box[2] * box[3] - inter
            if cls == o.cls and stamp - t <= PREDICT_S and inter > 0.3 * union:
                return z - self._travel(t, stamp), False
        z = self.fy * MIN_HEIGHT_M[o.cls] / max(o.box[3], 1)    # 2: box height, smallest plausible object
        return z, o.box[1] + o.box[3] >= self.img_h - 2         # 3: cut off by the image edge -> height useless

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

    def see(self, objs, stamp, arrived=None):
        if self.good is not None:                       # recovering from a fault: count healthy results in a row
            then = stamp if arrived is None else arrived
            if then - stamp > MAX_AGE_S:
                self.good = 0
            else:
                self.good = self.good + 1 if then - self.arrived <= STALE_S else 1
        seen, measured, used, crossing, why, beside = [], [], set(), 0, [], []
        moving = []
        self.tracks = [tr for tr in self.tracks if stamp - tr['seen'] <= 0.5]
        merged = self._merge_twins(objs)
        for o in merged:
            if o.cls not in MIN_HEIGHT_M or is_bonnet(o.box):
                continue
            covered = o.cls in VEHICLES and self._covered(o, merged)
            o = self._road_checked(o)
            z, cut_off = self._distance(o, stamp)
            has_z = math.isfinite(o.z) and o.z > 0
            if has_z and o.cls == 'person':               # a reading that jumps long cannot beat the box height
                o = o._replace(z=min(o.z, self.fy * PERSON_MAX_M / max(o.box[3], 1)))
                z = min(z, o.z)
            track, motion = None, None
            if has_z:
                if not covered:
                    measured.append((o.cls, o.box, o.z, stamp))
                track = self._track(o, stamp, used, covered)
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
                if covered and not track['only_covered']:           # used for this result only
                    track['s'], track['size'], track['boxes'], track['held'], track['shape'] = track['before']
            goes = bool(track) and not covered and o.cls in VEHICLES and self._moving(track, o.box, o.z, stamp)
            if self._in_lane(o.box, here):
                seen.append((o.cls, o.box, BUMPER_M if cut_off else z))   # no usable distance -> as if at the bumper
                moving.append(goes)
                if track:
                    track['lane'] = (o.cls, o.box, z, stamp)
                why.append((BUMPER_M if cut_off else z, o.cls, [int(v) for v in o.box], round(o.z, 2) if has_z else None, 'in lane'))
                if track:
                    track['was_in'], track['far'] = True, 0.0
            elif motion and not self._cleared(track, motion[0]) and self._on_course(o, here, motion):
                crossing += 1
                seen.append((o.cls, o.box, z))
                moving.append(False)
                track['lane'] = (o.cls, o.box, z, stamp)
                why.append((z, o.cls, [int(v) for v in o.box], round(o.z, 2), 'on course'))
            elif track and o.cls in TRACKED and self._edge_off_axis(o.box, here) < CAUTION_SIDE_M:
                if not self._cleared(track, motion[0] if motion else
                                     (o.box[0] + o.box[2] / 2 - self.cx) / self.fx * here - self._lane_right(here)):
                    beside.append(z)
                    track['beside'] = (z, stamp)
        for k, track in enumerate(self.tracks):          # in the lane a moment ago and not in this result: still there
            lane = track.get('lane')
            if k not in used and lane and stamp - lane[3] <= LOST_HOLD_S:
                cls, box, z, then = lane
                z -= self._travel(then, stamp)
                seen.append((cls, box, z))
                moving.append(False)
                why.append((z, cls, [int(v) for v in box], None, 'missed, carried'))
            waiting = track.get('beside')
            if k not in used and waiting and stamp - waiting[1] <= LOST_HOLD_S:
                beside.append(waiting[0] - self._travel(waiting[1], stamp))
        self.beside, self.crossing = beside, crossing
        self.nearest = min(why)[1:] if why else None   # (class, box, measured z, why) behind the gap, for the logs
        self.memory = [m for m in self.memory if stamp - m[3] <= PREDICT_S] + measured
        self.seen, self.moving, self.stamp = seen, moving, stamp
        self.arrived = stamp if arrived is None else arrived

    def _intended_speed(self):
        """The speed to be safe for: the command (cruise if stopped, as if about to drive), or the real one if higher."""
        return max(self.speed if self.speed > 0 else self.cruise, self.odo[-1][2] if self.odo else 0.0)

    @staticmethod
    def stop_gap(v):
        """Bumper gap needed to react and stop from speed v, keeping GAP_MIN_M."""
        return v * REACT_S + v * v / (2 * DECEL_MPS2) + GAP_MIN_M

    @staticmethod
    def stop_speed(gap):
        """The speed from which GENTLE braking (after GENTLE_DELAY_S) still stands STOP_AT_M short of `gap`."""
        if gap == math.inf:
            return math.inf
        room = max(gap - STOP_AT_M, 0.0)
        return GENTLE_MPS2 * (-GENTLE_DELAY_S + math.sqrt(GENTLE_DELAY_S ** 2 + 2 * room / GENTLE_MPS2))

    @classmethod
    def follow_speed(cls, gap):
        """Speed behind a moving vehicle `gap` ahead: FOLLOW_GAP_S behind it, clear of the emergency distance."""
        room = max(gap - GAP_MIN_M - FOLLOW_MARGIN_M, 0.0)           # invert stop_gap(v) <= gap - FOLLOW_MARGIN_M
        clear = DECEL_MPS2 * (-REACT_S + math.sqrt(REACT_S ** 2 + 2 * room / DECEL_MPS2))
        return min(gap / FOLLOW_GAP_S, clear)

    @staticmethod
    def slow_gap(v):
        """The gap at which stop_speed(gap) == v: closer than this, speed v has to come down."""
        return STOP_AT_M + v * GENTLE_DELAY_S + v * v / (2 * GENTLE_MPS2)

    def accel_limit(self, gap):
        """How fast the command may rise (m/s^2) with `gap` free ahead."""
        free = min(max((gap - self.slow_gap(self.cruise)) / ACCEL_SPAN_M, 0.0), 1.0)
        return ACCEL_MIN_MPS2 + (ACCEL_MAX_MPS2 - ACCEL_MIN_MPS2) * free

    def decide(self, now):
        travelled = max(self._travel(self.stamp, now), 0.0) if self.stamp is not None else 0.0   # since the image
        gaps = [(max(z - BUMPER_M - travelled, 0.0), cls) for cls, _, z in self.seen]
        gap = min((g for g, _ in gaps), default=math.inf)
        # FAULT: something we depend on is missing or old
        fault = None
        if self.stamp is None or now - self.arrived > STALE_S or now - self.stamp > MAX_AGE_S:
            fault = 'no perception'
        elif self.odo and now - self.odo[-1][0] > STALE_S:
            fault = 'no speed'
        if fault:
            if self.ran:
                self.good = 0
            return self._out(now, 0.0, fault, gap, 'FAULT')
        if self.good is not None and self.good < RECOVER_RESULTS:
            return self._out(now, 0.0, 'recovering', gap, 'FAULT')
        self.good, self.ran = None, True
        have = self.odo[-1][2] if self.odo else self.speed
        # standing in STOP_WAIT: remember where, and since when there has been RESTART_GROW_M more room
        if self.state == 'STOP_WAIT' and have < STANDING_V:
            self.stood = gap if self.stood is None else self.stood
            if gap >= min(self.stood + RESTART_GROW_M, ROOM_ENOUGH_M):
                self.room_since = now if self.room_since is None else self.room_since
            else:
                self.room_since = None
        elif self.state != 'STOP_WAIT':
            self.stood, self.room_since = None, None
        # STOP_WAIT, people: judged as if the car were at cruise speed, so it stops well short instead of creeping up
        person = min((g for g, cls in gaps if cls in WAIT_FOR), default=math.inf)
        limit = self.stop_gap(max(self.cruise, self._intended_speed()))
        if person <= limit * (WAIT_RELEASE if self.waiting else 1.0):
            self.waiting, self.last_threat = True, now
            return self._out(now, 0.0, 'brake', gap, 'STOP_WAIT')
        self.waiting = False
        if now - self.last_threat < CLEAR_HOLD_S:
            return self._out(now, 0.0, 'brake hold', gap, 'STOP_WAIT')
        # STOP_WAIT, hard backstop: anything else, only if needed at the speed the car has now; no ramp, no delay
        if gap <= self.stop_gap(have) + (HARD_RELEASE_M if self.hard else 0.0):
            self.hard, self.last_hard = True, now
            return self._out(now, 0.0, 'brake', gap, 'STOP_WAIT')
        self.hard = False
        if gap == math.inf and now - self.last_hard < CLEAR_HOLD_S:
            return self._out(now, 0.0, 'brake hold', gap, 'STOP_WAIT')     # it vanished right after a hard brake
        # each thing ahead allows a speed: to stand behind it, or, for a moving vehicle, to stay FOLLOW_GAP_S behind
        wanted = min([self.cruise] + [max(self.stop_speed(g), self.follow_speed(g)) if goes else self.stop_speed(g)
                                      for (g, _), goes in zip(gaps, self.moving)])
        near = min((max(z - BUMPER_M - travelled, 0.0) for z in self.beside), default=math.inf)
        cautious = max(self.stop_speed(near), CAUTION_MPS)      # as if they could step in, but never standing for it
        caution = cautious < wanted
        wanted = min(wanted, cautious)
        if self.stood is not None and (self.room_since is None or now - self.room_since < CLEAR_HOLD_S):
            return self._out(now, 0.0, 'brake hold', gap, 'STOP_WAIT')
        if wanted < (RESTART_MPS if self.speed == 0 else CRAWL_MPS):
            return self._out(now, 0.0, 'brake', gap, 'STOP_WAIT')
        # SLOW / DRIVE: move the command towards what is wanted, gently
        dt = 1 / 15 if self.last_tick is None else min(max(now - self.last_tick, 0.0), 0.2)
        fresh = self.last_tick is None or self.state in ('STOP_WAIT', 'FAULT')
        base = max(have, 0.0) if fresh else self.speed             # after a stop the ramp starts at the real speed
        if wanted < self.cruise - 1e-9:
            self.slow_at = now
        state = 'SLOW' if now - self.slow_at < CLEAR_HOLD_S else 'DRIVE'
        if state == 'SLOW' and wanted >= self.cruise - 1e-9:
            wanted = min(base, self.cruise)                       # clear again, but not for long enough: hold
        speed = min(wanted, base + self.accel_limit(min(gap, near)) * dt) if wanted > base else max(wanted, base - GENTLE_MPS2 * dt)
        self.stood, self.room_since = None, None
        return self._out(now, speed, 'cruise' if state == 'DRIVE' else 'caution' if caution else 'follow', gap, state)

    def _out(self, now, speed, reason, gap, state):
        self.speed, self.state, self.last_tick = speed, state, now
        return Decision(speed, reason, gap)


class SafetyGate:
    """Last stop before the car: latched e-stop, silent-planner brake, command limits."""
    MAX_SPEED, MAX_STEER = 30 / 3.6, 0.5

    def __init__(self):
        self.cmd, self.t, self.stopped = (0.0, 0.0), -math.inf, False

    def command(self, speed, steer, now):
        speed = min(max(speed, 0.0), self.MAX_SPEED) if math.isfinite(speed) else 0.0
        steer = min(max(steer, -self.MAX_STEER), self.MAX_STEER) if math.isfinite(steer) else 0.0
        self.cmd, self.t = (speed, steer), now

    def estop(self):
        self.stopped = True

    def reset(self):
        self.stopped = False

    def gate(self, now):
        speed, steer = self.cmd
        if self.stopped or now - self.t > STALE_S:
            speed = 0.0
        return speed, steer
