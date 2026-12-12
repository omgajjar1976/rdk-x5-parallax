"""What the car does at a signalled junction, straight through. Pure (no ROS).

The position comes from odometry (or, without it, dead reckoning); what the camera sees is in junction_vision."""

import math
from enum import Enum

import numpy as np

from junction_vision import AMBER, GREEN, RED
from lane_geom import centre_y
from signal_timing import MIN_CROSS_S
from car import FRONT_M, WHEELBASE_M
from lane_geom import MAX_STEER_RAD

STOP_MARGIN_M, STOP_DECEL = 0.5, 2.0  # gap left to the line; gentle braking
AGREE_M, AGREE_S = 0.8, 1.0  # sightings must put the line at the same place
SIGHTINGS_WITHOUT_LIGHT = 4
RESEAT_SIGHTINGS, RESEAT_WITHIN_M = (
    4,
    3.0,
)  # this many in a row that agree with each other but not with the held line move it (a line first
# seen far off can be held 1.5 m wrong); farther from it than this is other paint
EXPECT_UNCERTAIN_M = 1.5  # a line only predicted from the map (the camera has not confirmed it) can be this far off (drifts of 1.3 m were measured): the car stops this much short
EXPECT_FROM_M = (
    12.0  # the map's stop line brakes the car only this close: the camera's own sighting normally comes first
)


MAP_LINE_WITHIN_M = 2.5  # the map's line is at most 1.3 m out (measured): paint seen farther from it is not the stop line


def resample(points, step):
    """The polyline through points as points `step` metres apart (the last point kept)."""
    out = [points[0]]
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        n = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / step)))
        out += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(1, n + 1)]
    return out


class Approach:
    """The stop line as a place on the road, from sightings and the speedometer. Once two sightings agree it is held,
    also after the line has left the picture under the bonnet. There is no release yet: the car waits at the line."""

    def __init__(self):
        self.last = None  # (line position on the odometer, time) of the newest unconfirmed sighting
        self.count = 0  # unconfirmed sightings in a row that agree
        self.line = None  # confirmed position, metres on the odometer
        self.expected = None  # the map's prediction of the line (metres on the odometer): stands in while the camera has confirmed none

    def see(self, distance, odometer_then, t, signal_seen=True):
        """distance: from the rear axle in the image; odometer_then: metres driven when the image was taken.
        signal_seen: a traffic light was detected lately. With one, 2 agreeing sightings make a stop line; without, 4:
        the board's detector often has no lamp just then (it ran past the first line), and false paint was never seen
        more than twice in a row in the recorded drives (real lines 5 to 12 times)."""
        if distance is None:
            return
        at = odometer_then + distance
        if self.expected is not None and abs(at - self.expected) > MAP_LINE_WITHIN_M:
            return
        if self.line is not None:
            if abs(at - self.line) < AGREE_M:
                self.line += 0.3 * (at - self.line)  # refine
                self.last, self.count = None, 0
                return
            if abs(at - self.line) >= RESEAT_WITHIN_M:
                return
        if self.last is not None and t - self.last[1] <= AGREE_S and abs(at - self.last[0]) < AGREE_M:
            self.count += 1
            at = (at + self.last[0]) / 2
        else:
            self.count = 1
        self.last = (at, t)
        needed = RESEAT_SIGHTINGS if self.line is not None else (2 if signal_seen else SIGHTINGS_WITHOUT_LIGHT)
        if self.count >= needed:
            self.line = at
            self.last, self.count = None, 0

    def known(self, odometer):
        """The line the car stops for: the camera's, else the map's once the car is near it. Paint a car ahead covers is never seen."""
        if self.line is not None:
            return self.line
        if self.expected is not None and self.expected - odometer < EXPECT_FROM_M:
            return self.expected
        return None

    def adopt_expected(self):
        """The car stands at the line the map predicted and the camera never confirmed: that is the line."""
        if self.line is None:
            self.line = self.expected

    def remaining(self, odometer):
        """Metres the car may still move, or None while no line is known."""
        line = self.known(odometer)
        if line is None:
            return None
        return line - odometer - FRONT_M - STOP_MARGIN_M - (EXPECT_UNCERTAIN_M if self.line is None else 0.0)

    def speed_cap(self, odometer, decel=STOP_DECEL):
        r = self.remaining(odometer)
        if r is None:
            return None
        return 0.0 if r < 0.15 else (2 * decel * r) ** 0.5


CONFIRM = 4  # results in a row that must agree before the planner believes a state
HOLD_S = 0.5  # a confirmed state survives this long without a full reading (the detector drops the small pole head)


class Signal:
    """The light as the planner believes it: a state only after CONFIRM equal full readings, with no contrary one between."""

    def __init__(self):
        self.state, self.last, self.count, self.t = 0, 0, 0, -1e9

    def see(self, reading, t, overhead=0):
        """reading: straight_signal(); overhead: overhead_colour() of the same result."""
        if self.state == GREEN and overhead in (RED, AMBER):
            self.state, self.count = 0, 0  # either head not green: withdrawn at once
        if reading == 0:
            if t - self.t > HOLD_S:
                self.state, self.count = 0, 0
            return self.state
        self.count = self.count + 1 if reading == self.last else 1
        self.last, self.t = reading, t
        if reading != self.state:
            self.state = 0  # anything different: not trusted until confirmed
        if self.count >= CONFIRM:
            self.state = reading
        return self.state


ARM_NEEDED = 8  # straight-line readings before the car may leave the line
HANDOVER_FROM_M, CROSS_MAX_M = 30.0, 60.0  # lane camera trusted again from here; no lane by there: stop
HANDOVER_COUNT, REARM_M = 5, 25.0
HANDOVER_AFTER_TURN_M = 8.0  # after a turn the camera's lane may take over this far past the end of the turn's bend (not only 30 m from the line)
TURN_SETTLED_RAD = 0.08
TURN_MIN_RAD = math.radians(45)  # the path has finished its bend when its heading is this close to its final heading
REARM_LINE_M = 45.0  # ready for the next junction this far before its predicted line, whatever the distance since the last one: on a short
# block the 25 m came after the line (the car then never braked for it)
HANDOVER_SIDEWAYS_M, HANDOVER_HEADING = (
    3.5,
    0.1,
)  # the camera's lane may lie this far to the side of the held path (odometry drifts through a turn that
# stopped halfway behind a car: 3.4 m, 7 Dec; the next lane is 5.4 m away) and must point the same way within this (rad)
PATH_LOOKAHEAD_S = (
    1.2  # the steering aims this many seconds of driving ahead on the held path (plus 2 m, between 4 and 10 m)
)
PATH_AHEAD_M = 18.0  # how much of a held path is fitted as the lane to steer by
TURN_LATERAL_MPS2 = 0.8  # the sideways acceleration a bend of the held path may ask of the car (a 7 m turn: 2.7 m/s; at 3.7 m/s the car ran 4 m wide)
TURN_LOOK_M, TURN_BASE_M = (
    15.0,
    3.0,
)  # the bend is read this far ahead, from points this far apart; and this far behind: a car still
# finishing a turn (its heading lags the path) must not speed up as the bend leaves the window
TURN_MIN_MPS = 1.5
DEFAULT_AMBER_S = (
    3.0  # an amber lasts about this long until one has been watched (the road's own value is learned: LightWatch)
)
AMBER_RANGE_S = (1.0, 8.0)  # a watched amber outside this is not a whole amber (the view was lost, or it was not one)
EMERGENCY_DECEL = 4.5  # the hardest the car brakes for a light that turned too late for a comfortable stop (m/s2)
GREEN_ROLL_S = 1.5  # a green read this long, continuously, lets the car roll through the line without stopping first
ROLL_MARGIN_M = 1.0  # beyond the distance it takes to stop: too close to stop is committed, whatever the light does
COMMIT_PAST_LINE_M = 2.0  # a car this far past the line is in the junction: it clears it, whatever the light (it may not see it any more)
FRESH_S = 3.0  # a green counts only this soon after a red: later, too little of it is left


class LightWatch:
    """What the light has been doing, for any signal and any change: its colour state (RED, AMBER, GREEN, 0 = not read), since when, every change
    with its time, and how long its ambers last (learned from the ambers watched from start to end; DEFAULT_AMBER_S until then). A reading of
    nothing is no change: the head is small and the detector drops it for a moment (the state stands until HOLD_S, then it is not read)."""

    HOLD_S = 0.6  # a state survives this long without a reading
    KEPT = 5  # ambers remembered

    def __init__(self):
        self.state, self.since, self.seen_t = 0, None, -1e9
        self.events = []  # (time, from, to)
        self.ambers = []

    @staticmethod
    def _reading(colour, overhead):
        if RED in (colour, overhead):
            return RED
        if AMBER in (colour, overhead):
            return AMBER
        return GREEN if colour == GREEN else 0

    def see(self, colour, overhead, t):
        state = self._reading(colour, overhead)
        if state == 0:
            return
        self.seen_t = t
        if state == self.state:
            return
        if self.state == AMBER and self.since is not None and AMBER_RANGE_S[0] <= t - self.since <= AMBER_RANGE_S[1]:
            self.ambers = (self.ambers + [t - self.since])[-self.KEPT :]  # a whole amber watched: its length
        self.events.append((t, self.state, state))
        self.events = self.events[-20:]
        self.state, self.since = state, t

    @property
    def amber_s(self):
        return float(np.median(self.ambers)) if self.ambers else DEFAULT_AMBER_S

    def current(self, t):
        """The state, or 0 once nothing has been read for HOLD_S."""
        return self.state if t - self.seen_t <= self.HOLD_S else 0

    def for_s(self, state, t):
        """Seconds the light has been `state` without a change, or 0 (not that state, or not read)."""
        return t - self.since if self.current(t) == state and self.since is not None else 0.0

    def amber_left(self, t):
        """Seconds of amber left when it is amber now (a guess from the learned length), else 0."""
        return max(self.amber_s - self.for_s(AMBER, t), 0.0) if self.current(t) == AMBER else 0.0

    def unseen_s(self, t):
        return t - self.seen_t


class Stage(str, Enum):
    """Where the car is in crossing a junction. The values are what the planner's status message carries."""

    APPROACH = 'approach'  # looking for the stop line, slowing for it once found
    WAITING = 'waiting'  # standing at the line until the light changes from red to green
    CROSSING = 'crossing'  # following the straight line seen from the stop: there is no paint inside
    DONE = 'done'  # the camera's lane has taken over again
    LOST = 'lost'  # no lane on the far side: stay stopped


class Crossing:
    """A signalled junction, straight through. The stage changes only in these places:

      APPROACH -> WAITING   standing at the stop line                      (move_by)
      WAITING  -> CROSSING  a red-to-green change, with the lane line held  (see_signal)
      CROSSING -> DONE      the camera's lane agrees with the held line     (see_lane)
      CROSSING -> LOST      CROSS_MAX_M driven without that                 (see_lane)
      DONE     -> APPROACH  REARM_M farther on, ready for the next junction (move_by)

    The position is dead reckoning from odometry, or from speed and commanded steering without it."""

    def __init__(self):
        self.x = self.y = self.th = self.odo = self.speed = self.t = 0.0
        self.last_line = None
        self.reset()

    def reset(self):
        crossed = getattr(self, 'approach', None)
        self.last_line = (
            crossed.line if crossed is not None else None
        )  # where the junction just behind had its line (odometer m)
        self._enter(Stage.APPROACH)
        self.approach, self.arm, self.seen_red, self.reds = Approach(), [], False, 0
        self.red_t = -1e9  # when red was last read
        self.line, self.start, self.agree = None, 0.0, 0
        self.handover_m = HANDOVER_FROM_M  # driven this far into the crossing, the camera's lane may be taken over
        self.map_path = None  # (points in the dead-reckoning frame, half lane width) from the map, kept up to date while the car moves
        self.path, self.path_half = None, 0.0  # the path held through the junction, in the dead-reckoning frame
        self.pending_line = None  # the map's predicted next line, told while the last junction is still being left
        self.rolling, self.emergency = (
            False,
            False,
        )  # rolling through a green; braking hard for a light that changed too late
        self.watch = LightWatch()  # what the light has been doing, from the planner's confirmed state

    def _enter(self, stage):
        """The only place the stage changes (the planner logs each change)."""
        if stage == Stage.DONE:
            self.last_line = (
                self.approach.line
            )  # the junction just crossed: the route's later places are measured from its line
        self.state = stage

    def move(self, speed, steer, dt):
        """Without odometry: speed m/s and the COMMANDED steering angle (rad, left positive) over dt seconds."""
        self.move_by(speed * dt, speed * dt * math.tan(steer) / WHEELBASE_M, speed)

    def move_by(self, ds, dth, speed):
        """ds metres driven and dth radians turned (left positive) since the last call."""
        self.th += dth
        self.x += ds * math.cos(self.th)
        self.y += ds * math.sin(self.th)
        self.odo += ds
        self.speed = speed
        self._commit()
        if self.state == Stage.APPROACH and speed < 0.1:
            left = self.approach.remaining(self.odo)
            if left is not None and left < 0.5:
                self.approach.adopt_expected()
                self._enter(Stage.WAITING)
        if self.state == Stage.DONE and (
            self.odo - self.start > REARM_M
            or (self.pending_line is not None and self.pending_line - self.odo < REARM_LINE_M)
        ):
            pending = self.pending_line
            self.reset()
            self.approach.expected = pending

    def expect_line(self, odometer):
        """The map says the next stop line is at this odometer reading."""
        if self.state == Stage.DONE:  # still leaving the last one: kept until the car is ready for this
            self.pending_line = odometer
        else:
            self.approach.expected = odometer

    def see_map_path(self, points, half):
        """The map's path through this junction placed on the car's measured lane (guidance.Guide.path), while approaching and waiting. It is kept
        as a point every metre: the steering aims at points of it, and a drawn lane has vertices tens of metres apart."""
        if self.state in (Stage.APPROACH, Stage.WAITING):
            c, s = (
                math.cos(self.th),
                math.sin(self.th),
            )  # kept in the dead-reckoning frame: valid however the car moves on before the green
            self.map_path = (
                [(self.x + c * px - s * py, self.y + s * px + c * py) for px, py in resample(points, 1.0)],
                half,
            )

    def see_arm(self, line):
        if self.state == Stage.WAITING and line is not None:
            self.arm = (self.arm + [line])[-40:]

    def see_signal(self, colour, overhead=0, t=0.0, told=None):
        """The light as the planner believes it. At the line: leave only on a CHANGE from red to green that we watched: the whole green
        phase is then ahead. told (colour, seconds left) is the junction's own timetable, when the car is sent one: with it saying green and
        time enough left, the camera's green is taken without having watched it change; saying anything but green it keeps the car standing.
        It never starts the car by itself. A green first read more than FRESH_S after the last red is let go - the car once left 8 s into a 12 s green
        that it had failed to read - and amber cancels. The red may come from the overhead head alone; the green may not.
        On the approach a green read for GREEN_ROLL_S lets the car roll through (rolling_go)."""
        self._watch(colour, overhead, t)
        if self.state != Stage.WAITING:
            return
        if RED in (colour, overhead):
            self.reds += 1
            self.seen_red = self.seen_red or self.reds >= CONFIRM
            self.red_t = t
            return
        if colour or overhead:
            self.reds = 0
        if AMBER in (colour, overhead):
            self.seen_red = False  # the green is over: wait for the next red
        if (
            colour != GREEN
            or (told is not None and told[0] != 'green')
            or not (self.map_path or len(self.arm) >= ARM_NEEDED)
        ):
            return
        watched = self.seen_red and t - self.red_t <= FRESH_S
        if watched or (told is not None and told[1] >= MIN_CROSS_S):
            self._start_crossing()

    def _watch(self, colour, overhead, t):
        self.watch.see(colour, overhead, t)
        self.t = t

    def rolling_go(self):
        """True while the approach to the line is not to stop at. A green read for GREEN_ROLL_S, with the map's path placed for the way
        through, lets the car roll on. The light changes before the line (the dilemma zone, as real stacks decide it): room to stop
        comfortably (v^2 / 2 STOP_DECEL and a margin) - stop; no room for that but room to stop at EMERGENCY_DECEL, and the amber (as long as the
        ambers here have been) would be over before the car is at the line - stop hard; else go on, committed. Never without the path: the way
        through a junction is not painted."""
        r = self.approach.remaining(self.odo)
        if self.map_path is None or r is None:
            self.rolling = self.emergency = False
            return False
        if self.watch.for_s(GREEN, self.t) >= GREEN_ROLL_S:
            self.rolling, self.emergency = True, False
            return True
        if not self.rolling:
            self.emergency = False
            return False
        comfortable = self.speed**2 / (2 * STOP_DECEL) + ROLL_MARGIN_M
        if r > comfortable:
            self.rolling = False  # the light changed with room to stop: stop
            return False
        hard = self.speed**2 / (2 * EMERGENCY_DECEL)
        to_line = max(r + STOP_MARGIN_M, 0.0) / max(self.speed, 0.1)
        if r > hard and to_line > self.watch.amber_left(self.t):
            self.emergency = True  # it cannot be at the line while the amber lasts, and it can still stop: stop hard
            return False
        self.emergency = False
        return True  # too close to stop, or in time: committed

    def _commit(self):
        """The car's front is past the line: a rolling car goes into the junction; any car 2 m or more past it clears the junction, whatever
        the light shows (stopped there it may see no light at all: the heads are above and behind it)."""
        if self.state not in (Stage.APPROACH, Stage.WAITING) or self.map_path is None:
            return
        line = self.approach.known(self.odo)
        if line is None:
            return
        past = self.odo + FRONT_M - line
        if past >= COMMIT_PAST_LINE_M or (self.rolling and past >= 0.0):
            self.approach.adopt_expected()
            self._start_crossing()

    def _start_crossing(self):
        """Into the junction, following the map's path (or, without one, the straight line seen from the stop)."""
        c, s = math.cos(self.th), math.sin(self.th)
        if self.map_path:  # the map's path through the junction, in the dead-reckoning frame
            self.path, self.path_half = list(self.map_path[0]), self.map_path[1]
            self.line = (self.x, self.y, self.th, self.path_half)  # (only to say that a line is held)
            self.handover_m = self._handover_after(self.path)
        else:
            a, b, half = np.median(np.array(self.arm), 0)
            # a point of the line and its direction, in the dead-reckoning frame
            self.line = (self.x - s * a, self.y + c * a, self.th + math.atan(b), float(half))
        self.start = self.odo
        self._enter(Stage.CROSSING)

    @staticmethod
    def _handover_after(path):
        """Metres into the crossing from which the camera's lane may take over: after a turn of 45 degrees or more, HANDOVER_AFTER_TURN_M past
        the end of its bend (the dead-reckoned path drifts through a turn and a stop in it: 1-2 m wide a few metres on, 7 Dec / 9 Dec, while the
        camera saw the lane clearly); otherwise HANDOVER_FROM_M."""
        if len(path) < 3:
            return HANDOVER_FROM_M
        heads = [
            math.atan2(b[1] - a[1], b[0] - a[0])
            for a, b in zip(path, path[1:])
            if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6
        ]
        if len(heads) < 2:
            return HANDOVER_FROM_M

        def turn(a, b):
            return math.atan2(math.sin(a - b), math.cos(a - b))

        final = heads[-1]
        if abs(turn(final, heads[0])) < TURN_MIN_RAD:
            return HANDOVER_FROM_M
        last = max(
            i for i, h in enumerate(heads) if abs(turn(h, final)) > TURN_SETTLED_RAD
        )  # the last segment still bending
        end_m = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[: last + 2], path[1 : last + 2]))
        return min(HANDOVER_FROM_M, end_m + HANDOVER_AFTER_TURN_M)

    def path_steering(self, speed):
        """Steering angle (rad, left positive) to follow the held map path: pure pursuit on the path itself, aimed at the point
        a lookahead along it from the car's nearest point. None when no path is held. (A parabola fitted to a turn is not the turn.)"""
        if not self.path:
            return None
        c, s = math.cos(self.th), math.sin(self.th)
        pts = [(c * (x - self.x) + s * (y - self.y), -s * (x - self.x) + c * (y - self.y)) for x, y in self.path]
        nearest = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0], pts[i][1]))
        lookahead = min(max(PATH_LOOKAHEAD_S * speed + 2.0, 4.0), 10.0)
        walked, target = 0.0, pts[-1]
        for a, b in zip(pts[nearest:], pts[nearest + 1 :]):
            seg = math.hypot(b[0] - a[0], b[1] - a[1])
            if walked + seg >= lookahead:
                f = (lookahead - walked) / seg if seg else 0.0
                target = (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
                break
            walked += seg
        else:  # the path ends before the lookahead: carry its last direction on
            a, b = pts[-2], pts[-1]
            d = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
            extra = lookahead - walked
            target = (b[0] + (b[0] - a[0]) / d * extra, b[1] + (b[1] - a[1]) / d * extra)
        reach = math.hypot(target[0], target[1]) or 1.0
        angle = math.atan2(
            2.0 * WHEELBASE_M * target[1] / reach, reach
        )  # 2 L sin(alpha) / reach, sin(alpha) = y / reach
        return max(-MAX_STEER_RAD, min(MAX_STEER_RAD, angle))

    def path_ahead(self):
        """The held map path from the car on, in the car's present frame, every 0.5 m for 35 m (straight on past its end), or None."""
        if not self.path:
            return None
        c, s = math.cos(self.th), math.sin(self.th)
        pts = [(c * (x - self.x) + s * (y - self.y), -s * (x - self.x) + c * (y - self.y)) for x, y in self.path]
        dense = []
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            n = max(1, int(math.hypot(bx - ax, by - ay) / 0.5))
            dense += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
        dense.append(pts[-1])
        (ax, ay), (bx, by) = pts[-2], pts[-1]
        d = math.hypot(bx - ax, by - ay) or 1.0
        dense += [(bx + (bx - ax) / d * 0.5 * k, by + (by - ay) / d * 0.5 * k) for k in range(1, 71)]
        first = min(range(len(dense)), key=lambda i: math.hypot(dense[i][0], dense[i][1]))
        return dense[first : first + 71]

    def _path_lane(self):
        """The held path as a lane fit (c0, c1, c2, half) in the car's present frame: the path from the car on for PATH_AHEAD_M
        (the steering looks 7 to 12 m ahead: a longer stretch of a bend is not a parabola)."""
        c, s = math.cos(self.th), math.sin(self.th)
        pts = [(c * (x - self.x) + s * (y - self.y), -s * (x - self.x) + c * (y - self.y)) for x, y in self.path]
        dense = []  # every 0.5 m along the path
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            n = max(1, int(math.hypot(bx - ax, by - ay) / 0.5))
            dense += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
        dense.append(pts[-1])
        near = [p for p in dense if -1.0 <= p[0] <= PATH_AHEAD_M]
        if len(near) < 6 or max(p[0] for p in near) < 8.0:  # the path ends: carry its last direction on
            (ax, ay), (bx, by) = pts[-2], pts[-1]
            d = math.hypot(bx - ax, by - ay) or 1.0
            near += [(bx + (bx - ax) / d * k, by + (by - ay) / d * k) for k in range(1, 31)]
            near = [p for p in near if -1.0 <= p[0] <= PATH_AHEAD_M]
        if len(near) < 3:
            return (0.0, 0.0, 0.0, self.path_half)
        xs, ys = np.array([p[0] for p in near]), np.array([p[1] for p in near])
        c2, c1, c0 = np.polyfit(xs, ys, 2)
        return (float(c0), float(c1), float(c2), self.path_half)

    def virtual_lane(self):
        """The held line (or path) as a lane fit (c0, c1, c2, half) in the car's present frame."""
        if self.path:
            return self._path_lane()
        px, py, th, half = self.line
        dx, dy = px - self.x, py - self.y
        c, s = math.cos(self.th), math.sin(self.th)
        ahead, left = c * dx + s * dy, -s * dx + c * dy
        slope = math.tan(th - self.th)
        return (left - slope * ahead, slope, 0.0, half)

    def see_lane(self, fit):
        """The camera's lane while crossing: taken over once it keeps agreeing with the held line on the far side."""
        if self.state != Stage.CROSSING:
            return
        if self.odo - self.start > CROSS_MAX_M:
            self._enter(Stage.LOST)
            return
        if self.odo - self.start < self.handover_m:
            self.agree = 0
            return
        if fit is None:
            return  # no lane in this picture: not a disagreement (the tracker may find one only every few frames), the count stays
        v = self.virtual_lane()
        same = (
            abs(centre_y(fit, 10.0) - centre_y(v, 10.0)) < HANDOVER_SIDEWAYS_M
            and abs(fit[1] + 20.0 * fit[2] - v[1]) < HANDOVER_HEADING
        )
        self.agree = self.agree + 1 if same else 0
        if self.agree >= HANDOVER_COUNT:
            self.start = self.odo
            self._enter(Stage.DONE)

    def curve_speed_cap(self):
        """The speed the bend of the held path ahead allows (TURN_LATERAL_MPS2 sideways), or None on a straight one or without a path.
        Taken at 5.6 m/s the car understeered through a 7 m turn and ended 2 m wide of its lane."""
        if not self.path:
            return None
        c, s = math.cos(self.th), math.sin(self.th)
        pts = [(c * (x - self.x) + s * (y - self.y), -s * (x - self.x) + c * (y - self.y)) for x, y in self.path]
        nearest = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0], pts[i][1]))
        base, curvature = int(TURN_BASE_M), 0.0
        ahead = pts[
            max(0, nearest - 2 * base) : nearest + int(TURN_LOOK_M) + base + 1
        ]  # the path is a point every metre
        headings = [math.atan2(q[1] - p[1], q[0] - p[0]) for p, q in zip(ahead, ahead[1:])]
        for h0, h1 in zip(headings, headings[base:]):  # the heading change over `base` metres of path, per metre
            curvature = max(curvature, abs(math.atan2(math.sin(h1 - h0), math.cos(h1 - h0))) / base)
        if curvature < 1e-3:
            return None
        return max(TURN_MIN_MPS, math.sqrt(TURN_LATERAL_MPS2 / curvature))

    def speed_cap(self):
        """-> the most the car may drive because of this junction, or None."""
        if self.state == Stage.APPROACH:
            if self.rolling_go():
                return None
            return self.approach.speed_cap(self.odo, EMERGENCY_DECEL if self.emergency else STOP_DECEL)
        if self.state == Stage.CROSSING:
            return self.curve_speed_cap()
        return 0.0 if self.state in (Stage.WAITING, Stage.LOST) else None
