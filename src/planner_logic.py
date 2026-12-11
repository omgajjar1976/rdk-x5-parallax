"""Pure decision logic for the planner and safety nodes (no ROS): the decision flow in docs/stage2.

States (Mode): DRIVE, SLOW, STOP_WAIT, FAULT (the safety node's e-stop is above them all). FAULT: no new result for
0.3 s, its image older than 0.5 s, or no speedometer -> brake; leaving it takes 3 healthy results. Then by what is in
the lane (see road_users for how that is judged):
- a person or cyclist (in it, or about to be) inside the stopping distance FROM CRUISE SPEED -> brake and WAIT: the car
  never creeps towards them, and waits CLEAR_HOLD_S after they have gone.
- anything else inside the stopping distance at the speed the car has NOW -> brake; once slower it follows again.
- a vehicle seen to be MOVING is followed FOLLOW_GAP_S behind (the emergency brake above still treats it as standing);
- something else ahead that gentle braking can handle -> SLOW: the command falls at most 2.0 m/s^2 and stands about
  3.5 m short. The command rises 2.5 m/s^2 on an open road, down to 1.0 the nearer the closest thing in the lane is.
  Standing, it drives on after the gap has grown 0.8 m, or is 5 m or more, for 1.0 s.
- someone just beside the lane who has not crossed it is passed at walking pace (reason 'caution').
Else cruise. So where the car ends behind a standing vehicle does not depend on where one brake happened to fall.
All times are simulator seconds, all distances metres. Own speed comes from the car's speedometer (odometry());
without one the last commanded speed stands in, which is wrong while the car is still speeding up or slowing down.
"""

import math
from collections import namedtuple
from enum import Enum

from road_users import TWO_WHEELERS, Obj, RoadUsers, is_bonnet  # noqa: F401  (Obj and is_bonnet are part of this module's interface)
from car import BUMPER_M, CAM_FORWARD_M, MAX_STEER_RAD  # noqa: F401

Decision = namedtuple('Decision', 'speed reason gap')  # gap = front bumper to the nearest object in the lane

STALE_S = 0.3  # silence: no new result / no new planner command
MAX_AGE_S = 0.5  # the image behind the current result (travel since the image is subtracted from the gap)
REACT_S, DECEL_MPS2, GAP_MIN_M = 0.5, 3.5, 3.0  # DECEL is cautious: measured 4.0 m/s^2 from 20 km/h in the sim
GENTLE_MPS2 = 2.0  # SLOW lowers the speed command at most this fast
# the command rises faster the more free road there is: ACCEL_MIN up to where slowing would start for cruise speed, then
# linearly to ACCEL_MAX at ACCEL_SPAN_M farther (and on an empty road)
ACCEL_MIN_MPS2, ACCEL_MAX_MPS2, ACCEL_SPAN_M = 1.0, 2.5, 15.0
STOP_AT_M = 3.5  # gentle braking aims to stand here: 0.5 m outside the hard backstop, or noise makes it chatter
GENTLE_DELAY_S = 0.8  # the gentle plan allows for a car that lags its command, so it stays clear of the backstop
RECOVER_RESULTS = 3  # healthy results in a row needed to leave FAULT
RESTART_GROW_M = 0.8  # standing close: drive on only after the gap has grown this much, for CLEAR_HOLD_S
ROOM_ENOUGH_M = 5.0  # ...or at least this much room for CLEAR_HOLD_S: else a distance held while standing traps it
STANDING_V = 0.1  # speedometer below this = standing
CLEAR_HOLD_S = 1.0
WAIT_FOR = ('person', *TWO_WHEELERS)  # stop and wait for these, never creep up to them
WAIT_RELEASE = 1.5  # stopped for a person: keep waiting until they are out of the lane or 1.5 x farther
HARD_RELEASE_M = 0.5  # hysteresis on the emergency brake for vehicles
CRAWL_MPS, RESTART_MPS = 0.25, 0.5  # follow: stand below CRAWL; from standstill wait until RESTART is possible
# FOLLOWING a vehicle that is seen to be moving: keep FOLLOW_GAP_S behind it instead of planning to stand behind it.
# The emergency brake does not change: it still treats every vehicle as if it stood.
FOLLOW_GAP_S = 2.0
# ...but never planned closer than the emergency distance plus this: at 10 km/h the two are the same 5.6 m, and the car
# was braking hard 31 times in 38 s (laptop). Slow following is then a little over 2 s (comfort before the number).
FOLLOW_MARGIN_M = 0.6
CAUTION_MPS = 1.5  # passing speed beside someone who may step in: stops in about 1 m


class Mode(str, Enum):
    """The driving state machine. The values are what the planner's status message carries."""

    DRIVE = 'DRIVE'  # way clear: up to cruise
    SLOW = 'SLOW'  # something ahead that gentle braking can handle
    STOP_WAIT = 'STOP_WAIT'  # braking or standing for something
    FAULT = 'FAULT'  # something the car depends on is missing or old


class Planner(RoadUsers):
    def __init__(self, fx, fy, cx, img_h, cruise_mps, cam_height_m=0.0, cy=None):
        super().__init__(fx, fy, cx, img_h, cruise_mps, cam_height_m, cy)
        self.stamp = None  # of the newest perception
        self.arrived = -math.inf  # when that result reached the planner
        self.state = Mode.FAULT  # until the first result and speed arrive; changes only in _out()
        self.last_tick = None  # time of the previous decision (for the ramps)
        self.ran = False  # has been healthy once: from then on a fault needs RECOVER_RESULTS to clear
        self.good = None  # healthy results counted since the last fault; None = no fault to recover from
        self.slow_at = -math.inf  # last time the way ahead asked for less than cruise
        self.stood, self.room_since = None, None  # gap at which it came to stand; since when there is room again
        self.last_threat = -math.inf  # last brake for a person
        self.waiting = False  # stopped for a person who is still there
        self.hard, self.last_hard = False, -math.inf  # emergency braking for a vehicle

    def see(self, objs, stamp, arrived=None):
        """The detections of the image taken at `stamp`, received at `arrived`."""
        if self.good is not None:  # recovering from a fault: count healthy results in a row
            then = stamp if arrived is None else arrived
            if then - stamp > MAX_AGE_S:
                self.good = 0
            else:
                self.good = self.good + 1 if then - self.arrived <= STALE_S else 1
        self.sense(objs, stamp)
        self.stamp = stamp
        self.arrived = stamp if arrived is None else arrived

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
        return GENTLE_MPS2 * (-GENTLE_DELAY_S + math.sqrt(GENTLE_DELAY_S**2 + 2 * room / GENTLE_MPS2))

    @classmethod
    def follow_speed(cls, gap):
        """Speed behind a moving vehicle `gap` ahead: FOLLOW_GAP_S behind it, clear of the emergency distance."""
        room = max(gap - GAP_MIN_M - FOLLOW_MARGIN_M, 0.0)  # invert stop_gap(v) <= gap - FOLLOW_MARGIN_M
        clear = DECEL_MPS2 * (-REACT_S + math.sqrt(REACT_S**2 + 2 * room / DECEL_MPS2))
        return min(gap / FOLLOW_GAP_S, clear)

    @staticmethod
    def slow_gap(v):
        """The gap at which stop_speed(gap) == v: closer than this, speed v has to come down."""
        return STOP_AT_M + v * GENTLE_DELAY_S + v * v / (2 * GENTLE_MPS2)

    def accel_limit(self, gap):
        """How fast the command may rise (m/s^2) with `gap` free ahead."""
        free = min(max((gap - self.slow_gap(self.cruise)) / ACCEL_SPAN_M, 0.0), 1.0)
        return ACCEL_MIN_MPS2 + (ACCEL_MAX_MPS2 - ACCEL_MIN_MPS2) * free

    # ---- the decision, in order of priority: the first step with an answer wins
    def decide(self, now):
        travelled = max(self._travel(self.stamp, now), 0.0) if self.stamp is not None else 0.0  # since the image
        gaps = [(max(z - BUMPER_M - travelled, 0.0), cls) for cls, _, z in self.seen]
        gap = min((g for g, _ in gaps), default=math.inf)
        fault = self._fault(now)
        if fault:
            return self._out(now, 0.0, fault, gap, Mode.FAULT)
        have = self.odo[-1][2] if self.odo else self.speed
        self._watch_room(now, gap, have)
        decision = self._wait_for_person(now, gaps, gap)
        if decision is None:
            decision = self._hard_brake(now, gap, have)
        if decision is None:
            decision = self._drive_or_slow(now, gaps, gap, have, travelled)
        return decision

    def _fault(self, now):
        """-> why the car must not drive: something it depends on is missing or old, or only just back. Else None."""
        fault = None
        if self.stamp is None or now - self.arrived > STALE_S or now - self.stamp > MAX_AGE_S:
            fault = 'no perception'
        elif self.odo and now - self.odo[-1][0] > STALE_S:
            fault = 'no speed'
        if fault:
            if self.ran:
                self.good = 0
            return fault
        if self.good is not None and self.good < RECOVER_RESULTS:
            return 'recovering'
        self.good, self.ran = None, True
        return None

    def _watch_room(self, now, gap, have):
        """Standing in STOP_WAIT: remember where, and since when there has been RESTART_GROW_M more room."""
        if self.state == Mode.STOP_WAIT and have < STANDING_V:
            self.stood = gap if self.stood is None else self.stood
            if gap >= min(self.stood + RESTART_GROW_M, ROOM_ENOUGH_M):
                self.room_since = now if self.room_since is None else self.room_since
            else:
                self.room_since = None
        elif self.state != Mode.STOP_WAIT:
            self.stood, self.room_since = None, None

    def _wait_for_person(self, now, gaps, gap):
        """STOP_WAIT, people: judged as if the car were at cruise speed, so it stops well short instead of creeping up."""
        person = min((g for g, cls in gaps if cls in WAIT_FOR), default=math.inf)
        limit = self.stop_gap(max(self.cruise, self._intended_speed()))
        if person <= limit * (WAIT_RELEASE if self.waiting else 1.0):
            self.waiting, self.last_threat = True, now
            return self._out(now, 0.0, 'brake', gap, Mode.STOP_WAIT)
        self.waiting = False
        if now - self.last_threat < CLEAR_HOLD_S:
            return self._out(now, 0.0, 'brake hold', gap, Mode.STOP_WAIT)
        return None

    def _hard_brake(self, now, gap, have):
        """STOP_WAIT, hard backstop: anything else, only if needed at the speed the car has now; no ramp, no delay."""
        if gap <= self.stop_gap(have) + (HARD_RELEASE_M if self.hard else 0.0):
            self.hard, self.last_hard = True, now
            return self._out(now, 0.0, 'brake', gap, Mode.STOP_WAIT)
        self.hard = False
        if gap == math.inf and now - self.last_hard < CLEAR_HOLD_S:
            return self._out(now, 0.0, 'brake hold', gap, Mode.STOP_WAIT)  # it vanished right after a hard brake
        return None

    def _drive_or_slow(self, now, gaps, gap, have, travelled):
        """SLOW / DRIVE: move the command towards what is wanted, gently."""
        delay = (
            max(now - self.stamp, 0.0) if self.stamp is not None else 0.0
        )  # the lead has driven on since the image, as we have
        # each thing ahead allows a speed: to stand behind it, or, for a moving vehicle, to stay FOLLOW_GAP_S behind
        wanted = min(
            [self.cruise]
            + [
                max(self.stop_speed(g), self.follow_speed(g + lead * delay)) if goes else self.stop_speed(g)
                for (g, _), goes, lead in zip(gaps, self.moving, self.lead_speed)
            ]
        )
        near = min((max(z - BUMPER_M - travelled, 0.0) for z in self.beside), default=math.inf)
        cautious = max(self.stop_speed(near), CAUTION_MPS)  # as if they could step in, but never standing for it
        caution = cautious < wanted
        wanted = min(wanted, cautious)
        if self.stood is not None and (self.room_since is None or now - self.room_since < CLEAR_HOLD_S):
            return self._out(now, 0.0, 'brake hold', gap, Mode.STOP_WAIT)
        if wanted < (RESTART_MPS if self.speed == 0 else CRAWL_MPS):
            return self._out(now, 0.0, 'brake', gap, Mode.STOP_WAIT)
        dt = 1 / 15 if self.last_tick is None else min(max(now - self.last_tick, 0.0), 0.2)
        fresh = self.last_tick is None or self.state in (Mode.STOP_WAIT, Mode.FAULT)
        base = max(have, 0.0) if fresh else self.speed  # after a stop the ramp starts at the real speed
        if wanted < self.cruise - 1e-9:
            self.slow_at = now
        state = Mode.SLOW if now - self.slow_at < CLEAR_HOLD_S else Mode.DRIVE
        if state == Mode.SLOW and wanted >= self.cruise - 1e-9:
            wanted = min(base, self.cruise)  # clear again, but not for long enough: hold
        speed = (
            min(wanted, base + self.accel_limit(min(gap, near)) * dt)
            if wanted > base
            else max(wanted, base - GENTLE_MPS2 * dt)
        )
        self.stood, self.room_since = None, None
        return self._out(
            now, speed, 'cruise' if state == Mode.DRIVE else 'caution' if caution else 'follow', gap, state
        )

    def _out(self, now, speed, reason, gap, state):
        self.speed, self.state, self.last_tick = speed, state, now
        return Decision(speed, reason, gap)


class SafetyGate:
    """Last stop before the car: latched e-stop, silent-planner brake, command limits."""

    MAX_SPEED, MAX_STEER = 30 / 3.6, MAX_STEER_RAD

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
