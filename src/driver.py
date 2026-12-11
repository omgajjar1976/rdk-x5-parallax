"""The driver: everything the car knows, and the one command it gives. Pure (no ROS); planner_node feeds it.

  planner_logic.Planner   what is in the lane -> drive, slow, wait or fault
  junction.Crossing       stop line, traffic light, crossing on a held line (stop_line)
  lidar_geom.Guard        anything solid ahead, named by the camera or not (use_lidar)
  lane_geom               steering along the painted lane (steer)

One rule for speed: the planner proposes, the junction and the LiDAR may only lower it, and whoever sets the lowest
value gives the reason. All times are simulator seconds."""

import json
import math
from collections import namedtuple

from car import FRONT_M
from junction import STOP_DECEL, STOP_MARGIN_M, Crossing, Signal, Stage
from junction_vision import NAMES, overhead_colour, straight_signal
from lane_geom import lane_for, steering
from lane_memory import DISTRUST_M, LaneMemory
from lidar_geom import Guard, nearest
from guidance import Guide, LanePose
from planner_logic import Obj, Planner
from replan import LATER, NO_ROUTE, position, replan
from route_map import RouteMap, along
from signal_map import expected, ours
from signal_map import parse as parse_heads
from signal_timing import SignalTiming
from stereo_geom import nearer_check

# cam_height_m: camera above a flat road (0 = road distance off); steer False: straight road, steering 0
# stop_line: handle a signalled junction (needs steer); net_check_m: StereoNet second opinion under this distance (0 = off)
# signal_heads: the map's heads of the approach, 'ahead,left,height;...' (signal_map.py), 'none' = no map entry
# map_file, route_from ('lane,offset'), route_to ('road,offset'): the map and the route on it ('none' = no map: junctions are crossed
# on the painted straight lane)
Settings = namedtuple(
    'Settings',
    'cruise_mps cam_height_m steer stop_line use_lidar use_odom net_check_m signal_heads map_file route_from route_to',
    defaults=('none', 'none', 'none', 'none'),
)
INDICATE_M = 30.0  # the turn indicator starts this far before the stop line

Command = namedtuple('Command', 'speed steer reason')
Detection = namedtuple('Detection', 'cls box z lamp')  # box = (x, y, w, h) px; lamp = colour code or None

LIGHT_UNSEEN_S = 5.0  # waiting at a line this long without seeing any light: say so
LIGHT_RECENT_S = 1.5  # a light seen this recently counts towards believing a stop line
PLACE_MIN_MPS = 0.3  # the map path follows the camera's lane fit only while the car moves
ODOM_FRESH_S = 0.5  # older odometry is not used
ROI_PREDICTED_WIDEN = 1.7  # the regions the perception reads are this much larger while the line is only predicted
HOLD_SPEED_MPS = 3.5  # the most the car drives on the remembered lane alone (the camera sees nothing to confirm it)
DISTRUST_FRAMES = 3  # camera lanes in a row that differ from the memory before the camera is called wrong
# easing off for a red the timetable says will turn green: aim to arrive just after it does, never slower than GLIDE_MIN_MPS
GLIDE_FROM_M, GLIDE_MIN_MPS, GLIDE_AFTER_S = 8.0, 2.5, 1.0
REPLAN_WITHIN_M = 10.0  # a timetable received this soon after setting off still replans the route
PLAUSIBLE_C0_M, PLAUSIBLE_C1 = (
    4.0,
    0.45,
)  # a lane further to the side than 4 m or pointing 25 degrees off the car's way is not one (a fit of -0.64 rad
# came out of the search right after a junction and sent the car off the road)


class Driver:
    def __init__(self, settings):
        self.set = settings
        self.planner = None  # made once the camera is known
        self.junction = Crossing() if settings.stop_line else None
        self.lidar = Guard() if settings.use_lidar else None
        self.signal = Signal()
        self.signal_heads = parse_heads(settings.signal_heads)
        self.guide = self._make_guide(settings)
        self.timing, self.plan_text = None, None  # the junctions' timetable, once received
        self.route_map = RouteMap.load(settings.map_file) if self.guide is not None else None
        self.speeds, self.traffic_text = {}, None  # what traffic is making on slow roads
        self.goal = self.guide.goal if self.guide is not None else None
        self.replan_for, self.route_note = None, None  # why a new route is wanted; what the last attempt came to
        self.pose = LanePose()  # where the car stands in its lane on the approach, for placing the map's path
        self.speed = 0.0  # the speedometer
        self.angle = 0.0  # last steering command
        self.lane = None  # (fit, image stamp) of the last lane seen
        self.memory = (
            LaneMemory()
        )  # the lane carried on by odometry: the second opinion on the camera, and the lane when it sees none
        self.differing, self.lane_source = (
            0,
            'camera',
        )  # camera lanes in a row that disagree with the memory; where the lane in use comes from
        self.odom, self.odom_t = None, -1e9  # last (x, y, heading), when
        self.speed_t = None  # when the speedometer last spoke
        self.lamps, self.light_t, self.stop_seen = None, -1e9, None
        self.depths = {}  # image stamp -> StereoNet depth, uint16 mm; it arrives before the boxes
        self.net_seen = [0, 0, 0]  # results with boxes, of them with depth, distances brought nearer
        self.arrived = None  # (time a result arrived, its image age then, gap since the previous one)
        self.log_det = None  # the newest result as received, written once into the status (for replay)

    @staticmethod
    def _make_guide(settings, timing=None, t0=None):
        """The route on the map as junction movements, or None without a map and a route. With the junctions' timetable and the time the car
        sets off, the route counts the wait at each signal."""
        if 'none' in (settings.map_file, settings.route_from, settings.route_to):
            return None
        lane, offset = settings.route_from.split(',')
        road, goal = settings.route_to.split(',')
        route = RouteMap.load(settings.map_file).route(lane, float(offset), road, float(goal), timing=timing, t0=t0)
        if route is None or (timing is not None and any(link is None for link in route.links)):
            return None  # the car does not change lanes: a replanned route that needs it is no route
        return Guide(route, float(offset), float(goal))

    def signal_plan(self, text, now):
        """The junctions' timetable (signal_timing.py) as received. Before the car has set off, the route is planned again with it."""
        if text == self.plan_text:
            return
        try:
            self.timing = SignalTiming(json.loads(text))
        except (ValueError, KeyError, TypeError):
            return
        self.plan_text = text
        if (
            self.guide is not None
            and self.guide.index == 0
            and (self.junction is None or self.junction.odo < REPLAN_WITHIN_M)
        ):
            self.guide = self._make_guide(self.set, self.timing, now) or self.guide

    def traffic(self, text, now):
        """Slow roads as received: JSON {road: m/s}. A change asks for a new route."""
        if text == self.traffic_text:
            return
        try:
            speeds = {str(road): float(v) for road, v in json.loads(text).items()}
        except (ValueError, TypeError, AttributeError):
            return
        self.traffic_text = text
        if speeds == self.speeds:
            return
        self.speeds = speeds
        if self.guide is not None:
            self.replan_for = self.replan_for or 'traffic'

    def destination(self, text, now):
        """A new destination as received: 'road,metres along it'."""
        try:
            road, offset = text.split(',')
            goal = (road.strip(), float(offset))
        except ValueError:
            return
        if self.guide is not None and goal != self.goal and goal[0] in self.route_map.road_lanes:
            self.goal, self.replan_for = goal, 'destination'

    def _replan(self, now):
        """Plan again when something asked for it, as soon as the car is where a new route can still be followed."""
        junction = self.junction
        if self.replan_for is None or junction is None or junction.state not in (Stage.APPROACH, Stage.DONE):
            return
        result = replan(
            self.route_map, self.guide, junction.odo, junction.last_line, self.goal, self.timing, now, self.speeds
        )
        if result == LATER:
            return
        if result == NO_ROUTE:
            self.route_note = f'no route for the {self.replan_for}'
        elif result is None:
            self.route_note = f'kept the route ({self.replan_for})'
        else:
            self.guide = result
            self.route_note = f'new route ({self.replan_for})'
        self.replan_for = None

    def _map_status(self):
        """Where the car believes it is on the map, the roads still to drive and the destination (for the dashboard)."""
        if self.guide is None or self.junction is None:
            return None
        here = position(self.guide, self.junction.odo, self.junction.last_line)
        if here is None:
            return None
        lane, offset = here
        roads = self.guide.route.roads()
        return {
            'at': [round(v, 1) for v in along(lane.shape, offset)],
            'road': lane.road,
            'route': roads[roads.index(lane.road) :] if lane.road in roads else roads,
            'goal': [self.goal[0], self.goal[1]],
            'note': self.route_note,
        }

    def _told(self, t):
        """What the timetable says of the next junction movement of the route: (colour, seconds left), or None."""
        step = self.guide.current() if self.guide is not None else None
        if self.timing is None or step is None:
            return None
        return self.timing.state(step.lane.end, step.lane.road, step.dir, t)

    # ---- inputs
    def camera(self, fx, fy, cx, cy, height):
        """The camera's calibration. -> True the first time (the planner starts)."""
        if self.planner is not None or not fx > 0:
            return False
        self.planner = Planner(
            fx=fx, fy=fy, cx=cx, img_h=height, cruise_mps=self.set.cruise_mps, cam_height_m=self.set.cam_height_m, cy=cy
        )
        return True

    def stereonet_depth(self, key, depth):
        self.depths[key] = depth
        while len(self.depths) > 4:
            self.depths.pop(next(iter(self.depths)))

    def lidar_scan(self, points, stamp, now):
        junction = self.junction
        fit = path = None
        if junction is not None and junction.state == Stage.CROSSING:
            path = junction.path_ahead()  # through the junction on the map: look along it
            fit = None if path else junction.virtual_lane()
        else:
            fit = self.lane_in_use(now, stamp)[0] if self.set.steer else None
        self.lidar.see(nearest(points, fit, path), now, self.speed)

    def odometry(self, x, y, heading, speed, now):
        new = (x, y, heading)
        if self.junction is not None and self.odom is not None:
            dx, dy = new[0] - self.odom[0], new[1] - self.odom[1]
            ds = dx * math.cos(new[2]) + dy * math.sin(new[2])
            turned = math.atan2(math.sin(new[2] - self.odom[2]), math.cos(new[2] - self.odom[2]))
            self.junction.move_by(ds, turned, speed)
        self.odom, self.odom_t = new, now

    def speedometer(self, speed, now):
        # without fresh odometry the junction's position comes from the speed and the commanded steering
        if (
            self.junction is not None
            and now - self.odom_t > ODOM_FRESH_S
            and self.speed_t is not None
            and 0 < now - self.speed_t < ODOM_FRESH_S
        ):
            self.junction.move(speed, self.angle, now - self.speed_t)
        self.speed_t = now
        self.speed = speed
        if self.planner is not None:
            self.planner.odometry(now, speed)

    def lane_seen(self, data, now):
        """data: the perception node's lane message {stamp, fit, stop, arm}."""
        junction = self.junction
        if junction is not None and self.speed_t is not None:
            age = max(0.0, now - data['stamp'])
            self.stop_seen = data.get('stop')
            if junction.state == Stage.APPROACH:
                junction.approach.see(
                    self.stop_seen,
                    junction.odo - self.speed * age,
                    data['stamp'],
                    data['stamp'] - self.light_t < LIGHT_RECENT_S,
                )
            junction.see_arm(data.get('arm'))
            crossing_before = junction.state == Stage.CROSSING
            junction.see_lane(data['fit'])
            if crossing_before and junction.state == Stage.DONE:
                self.memory.clear()  # the lane remembered is the one before the junction: the camera's new lane is not to be judged by it
                self.differing = 0
                if self.guide is not None:
                    self.guide.advance()  # the junction movement is complete: the next one on the route
        if data['fit'] is not None and not self._plausible(data['fit']):
            data = {**data, 'fit': None}  # not a lane: as if the camera saw none (the memory, if it has one, steers)
        if data['fit'] is not None:
            self._verify_lane(data['fit'], now)
            self.lane = (tuple(data['fit']), data['stamp'])
            self._see_pose(data['fit'], now)
        # the lane message of a standing car may carry no fit (the lines are under the bonnet): the last lane seen is the one it stands in
        if junction is not None and self.speed_t is not None and self.guide is not None and self.lane is not None:
            self._place_map_path(self.lane[0], now)

    def detections(self, key, stamp, found, now):
        """found: [Detection] of the image identified by `key`, taken at `stamp`, received `now`."""
        objs = self._checked_objects(key, found)
        if self.junction is not None:
            self._read_light(found, stamp)
        previous = self.arrived[0] if self.arrived else now
        self.arrived = (now, now - stamp, now - previous)
        if self.set.steer:  # "in our lane" follows the bend the car is steering into
            crossing = self.junction is not None and self.junction.state == Stage.CROSSING
            self.planner.lane = self.junction.virtual_lane() if crossing else self.lane_in_use(now, stamp)[0]
            self.planner.path = self.junction.path_ahead() if crossing else None
        self.planner.see(objs, stamp, arrived=now)
        self.log_det = {
            'stamp': round(stamp, 3),
            'arrived': round(now, 3),
            'objs': [[o.cls, [int(v) for v in o.box], round(o.z, 2) if math.isfinite(o.z) else None] for o in objs],
        }

    def _checked_objects(self, key, found):
        """The detections as planner objects, near distances checked against StereoNet when that is on."""
        gate = self.set.net_check_m
        depth = self.depths.get(key)
        if gate and found:
            self.net_seen[0] += 1
            self.net_seen[1] += depth is not None
        objs = []
        for d in found:
            z = nearer_check(d.z, depth, d.box, gate) if gate else d.z
            self.net_seen[2] += z < d.z
            objs.append(Obj(d.cls, d.box, z))
        return objs

    def _read_light(self, found, stamp):
        heads = [(d.box, int(d.lamp)) for d in found if d.lamp is not None]
        centre_x = self.planner.cx
        reading = self._map_reading(heads)
        if reading is None:  # no map entry (or no line or lane yet): every upright head must agree
            over, reading = overhead_colour(heads, centre_x), straight_signal(heads, centre_x)
        else:
            over = 0  # the map lists the heads that count, overhead ones too
        self.junction.see_signal(self.signal.see(reading, stamp, over), over, stamp, self._told(stamp))
        self.lamps = [[int(v) for v in box] + [colour] for box, colour in heads]
        if heads:
            self.light_t = stamp

    def _expect_line(self):
        """Tell the junction where the map puts the next stop line, so that the car still stops when the paint is hidden (a car ahead
        covers it). Once per junction."""
        junction, guide = self.junction, self.guide
        if guide is None or junction.state not in (Stage.APPROACH, Stage.DONE):
            return
        if junction.pending_line is not None or (
            junction.state == Stage.APPROACH and junction.approach.expected is not None
        ):
            return  # (in DONE the approach is still the last junction's)
        line = guide.expected_line(junction.odo, junction.last_line)
        if line is not None:
            junction.expect_line(line)

    @staticmethod
    def _plausible(fit):
        """Could this be the lane the car is in? Within PLAUSIBLE_C0_M of the car's side and not turned PLAUSIBLE_C1 against it."""
        return (
            abs(fit[0]) <= PLAUSIBLE_C0_M
            and abs(fit[1]) <= PLAUSIBLE_C1
            and abs(fit[1] + 20.0 * fit[2]) <= 1.3 * PLAUSIBLE_C1
        )

    def _pose(self, now):
        """The rear axle's (x, y, heading) in the odometry frame, or None without fresh odometry."""
        return self.odom if self.odom is not None and now - self.odom_t <= ODOM_FRESH_S else None

    def _verify_lane(self, fit, now):
        """Double verification: the camera's lane against the one the odometry carried on from the last trusted lane. They agree: the camera's
        becomes the remembered lane. They differ by more than DISTRUST_M for DISTRUST_FRAMES in a row (the next lane's lines, a stray mark):
        the camera is not believed, the memory steers - until the memory runs out, when the camera is taken as the truth again."""
        pose = self._pose(now)
        if pose is None:
            return
        remembered = self.memory.predict(pose, now)
        if remembered is not None and abs(self.memory.differs(fit, remembered)) > DISTRUST_M:
            self.differing += 1
            return  # not remembered (and, after DISTRUST_FRAMES of them, not steered by)
        self.differing = 0
        self.memory.anchor_at(fit, pose, now)

    def lane_in_use(self, now, stamp=None):
        """-> (fit, source): the camera's lane while it is fresh and not distrusted, else the remembered one ('map hold'), else (None, None)."""
        pose = self._pose(now)
        camera = (
            lane_for(self.lane, stamp)
            if stamp is not None
            else (self.lane[0] if self.lane and now - self.lane[1] <= 1.0 else None)
        )
        if camera is not None and self.differing < DISTRUST_FRAMES:
            self.lane_source = 'camera'
            return camera, 'camera'
        remembered = self.memory.predict(pose, now) if pose is not None else None
        if remembered is not None:
            self.lane_source = 'map hold'
            return remembered, 'map hold'
        self.lane_source = 'camera'
        return (
            (camera, 'camera') if camera is not None else (None, None)
        )  # (a distrusted camera lane is the truth again once the memory has run out)

    def _see_pose(self, fit, now):
        """The approach's lane fits, for the car's pose in its lane (guidance.LanePose); dropped once the junction is crossed."""
        junction = self.junction
        if junction is None or self.guide is None:
            return
        if junction.state == Stage.APPROACH:
            approach = junction.approach
            line = approach.line if approach.line is not None else approach.expected
            if line is not None:
                self.pose.see(line - junction.odo, fit, self._pose(now))
        elif junction.state in (Stage.CROSSING, Stage.DONE):
            self.pose.clear()

    def _place_map_path(self, fit, now):
        """While approaching and waiting at the line: the route's next junction path, placed on the lane the car measures."""
        junction, step = self.junction, self.guide.current()
        line = junction.approach.known(junction.odo)
        if junction.state not in (Stage.APPROACH, Stage.WAITING) or step is None or line is None or fit is None:
            return
        if junction.map_path is not None and self.speed < PLACE_MIN_MPS:
            return  # standing: the placement made as the car came to the line stays (a later camera fit moved 1.2 degrees with traffic passing)
        if step.lane.stop_back_m > 0:
            points, half = Guide.path(step, line - junction.odo, self.pose.fit(fit, self._pose(now)))
            junction.see_map_path(points, half)

    def _map_heads(self):
        """The heads to look for: the setting's, else the map's entry for the lane the route takes into this junction."""
        if self.signal_heads:
            return self.signal_heads
        step = self.guide.current() if self.guide is not None else None
        if step is None:
            return []
        return parse_heads(step.lane.heads_l if step.dir in ('l', 'L') else step.lane.heads_s)

    def head_rois(self):
        """Where the map puts our heads in the picture now, [[u, v, w, h], ...], for the perception to read directly (junction_vision.read_region);
        None away from a junction's line, without a map entry, a lane or the camera."""
        junction = self.junction
        if (
            junction is None
            or self.planner is None
            or self.lane is None
            or junction.state not in (Stage.APPROACH, Stage.WAITING)
        ):
            return None
        wanted, line = self._map_heads(), junction.approach.known(junction.odo)
        if not wanted or line is None:
            return None
        line_x = line - junction.odo
        step = self.guide.current() if self.guide is not None else None
        fit = Guide.map_fit(step, line_x, self.lane[0]) if step is not None else self.lane[0]
        p = self.planner
        wide = (
            ROI_PREDICTED_WIDEN if junction.approach.line is None else 1.0
        )  # a line only predicted from the map can be 1.3 m off: so can the heads' places
        return [
            [round(u, 1), round(v, 1), round(w * wide, 1), round(h * wide, 1)]
            for u, v, w, h, mine in expected(wanted, line_x, fit, p.fx, p.fy, p.cx, p.cy)
            if mine and 0 < u < 2 * p.cx and 0 < v < 2 * p.cy
        ]

    def _map_reading(self, heads):
        """The colour the map's heads for this approach show, or None without a map entry, a confirmed line or a lane."""
        wanted = self._map_heads()
        if not wanted or self.junction.approach.line is None or self.lane is None:
            return None
        p = self.planner
        line_x = self.junction.approach.line - self.junction.odo  # ahead of the rear axle
        step = self.guide.current() if self.guide is not None else None
        fit = Guide.map_fit(step, line_x, self.lane[0]) if step is not None else self.lane[0]
        return ours(heads, expected(wanted, line_x, fit, p.fx, p.fy, p.cx, p.cy))

    # ---- the decision
    def ready(self):
        """No command before the camera and the speedometer are there: the car stays braked."""
        return self.planner is not None and bool(self.planner.odo)

    def step(self, now):
        """-> (Command, status dict for the planner's state topic)."""
        if self.junction is not None:
            if self.guide is not None:
                self._replan(now)
            self._expect_line()
        decision = self.planner.decide(now)
        speed, reason = float(decision.speed), decision.reason
        junction_cap = self.junction.speed_cap() if self.junction else None
        speed, reason, angle = self._steer(now, speed, reason, junction_cap)
        speed, reason = self._limit(now, speed, reason, junction_cap)
        self.angle = float(angle)
        command = Command(speed, float(angle), reason)
        return command, self._status(now, command, decision.gap, junction_cap)

    def _steer(self, now, speed, reason, junction_cap):
        if not self.set.steer:
            return speed, reason, 0.0
        junction = self.junction
        if junction is not None and junction.state == Stage.CROSSING:  # no paint to see: follow the held line
            self.lane_source = 'camera'  # (the path is the lane: no hold speed)
            angle = junction.path_steering(self.speed)  # the map's path: pure pursuit on it
            if angle is None:  # a painted straight lane held instead
                angle = steering(junction.virtual_lane(), 0.0, self.speed)
            if reason in ('clear', 'cruise'):
                reason = 'crossing junction'
        else:
            fit, source = self.lane_in_use(now)
            angle = steering(fit, 0.0, self.speed) if fit is not None else None
            if source == 'map hold' and reason in ('clear', 'cruise'):
                reason = 'lane hold'
        if angle is None:
            if junction_cap is None:
                return 0.0, 'no lane', 0.0
            angle = 0.0  # the lane paint ends before the stop line: hold straight for those last metres
        return speed, reason, angle

    def _glide(self, now):
        """The speed that arrives at the line just after the timetable's green, while it says red; else None. Only ever a lower speed."""
        junction, told = self.junction, self._told(now)
        if junction is None or told is None or told[0] != 'red' or junction.state != Stage.APPROACH or junction.rolling:
            return None
        line = (
            junction.approach.line if junction.approach.line is not None else junction.approach.expected
        )  # the map's, from far off
        if line is None:
            return None
        room = line - junction.odo - FRONT_M - STOP_MARGIN_M
        if room < GLIDE_FROM_M:
            return None
        wanted = room / (told[1] + GLIDE_AFTER_S)
        return wanted if wanted >= GLIDE_MIN_MPS else None

    def _goal_cap(self):
        """The most the car may drive to stop at the route's destination, or None while it is not the next place to stop at."""
        if self.guide is None or self.junction is None:
            return None
        goal = self.guide.goal_position(self.junction.last_line)
        if goal is None:
            return None
        remaining = goal - self.junction.odo
        return 0.0 if remaining < 0.15 else (2 * STOP_DECEL * remaining) ** 0.5

    def _limit(self, now, speed, reason, junction_cap):
        """Lower the speed to what the junction and the LiDAR allow. A junction's full stop is named even at speed 0."""
        junction = self.junction
        if junction_cap is not None and (junction_cap < speed or junction_cap == 0.0):
            speed, reason = (
                junction_cap,
                {Stage.LOST: 'no lane', Stage.CROSSING: 'turn'}.get(junction.state, 'stop line'),
            )
            if junction.state == Stage.WAITING and now - self.light_t > LIGHT_UNSEEN_S:
                reason = 'no light visible'  # stays stopped, but says why
        glide = self._glide(now)
        if glide is not None and glide < speed:
            speed, reason = glide, 'timing'
        if self.set.steer and self.lane_source == 'map hold' and HOLD_SPEED_MPS < speed:
            speed, reason = HOLD_SPEED_MPS, 'lane hold'
        goal_cap = self._goal_cap()
        if goal_cap is not None and (goal_cap < speed or goal_cap == 0.0):
            speed, reason = goal_cap, 'arrived' if goal_cap == 0.0 else 'destination'
        if self.lidar:
            lidar_cap, why = self.lidar.speed_cap(now, self.speed)
            if lidar_cap < speed:
                speed, reason = lidar_cap, why
        return speed, reason

    # ---- what the planner reports (read by the dashboard and the scorers; the held line also goes to perception)
    def held_line(self):
        """The straight line being followed through a junction, or None."""
        j = self.junction
        if not (j and j.line and j.state == Stage.CROSSING):
            return None
        return [round(float(v), 3) for v in j.virtual_lane()]

    def _lidar_status(self):
        if not self.lidar or self.lidar.last_scan is None:
            return None
        return {
            'gap': _rounded(self.lidar.gap, 2),
            'y': _rounded(self.lidar.y, 2),
            'object_speed': _rounded(self.lidar.object_speed, 1),
        }

    def indicator(self):
        """'left', 'right' or 'off': the turn the route takes next, from INDICATE_M before its stop line until the crossing is done."""
        j, step = self.junction, self.guide.current() if self.guide is not None else None
        if j is None or step is None or step.dir.lower() not in ('l', 'r'):
            return 'off'
        if j.state == Stage.APPROACH:
            left = j.approach.remaining(j.odo)
            if left is None or left > INDICATE_M:
                return 'off'
        elif j.state not in (Stage.WAITING, Stage.CROSSING):
            return 'off'
        return 'left' if step.dir.lower() == 'l' else 'right'

    def _status(self, now, command, gap, junction_cap):
        j = self.junction
        odom_fresh = self.odom and now - self.odom_t < ODOM_FRESH_S
        stop_line = None
        if j and j.state == Stage.APPROACH and junction_cap is not None:
            stop_line = round(j.approach.remaining(j.odo), 2)
        status = {
            't': round(now, 3),
            'state': self.planner.state,
            'reason': command.reason,
            'speed': round(command.speed, 2),
            'gap': round(gap, 2) if math.isfinite(gap) else None,
            'steer': round(command.steer, 4),
            'lane': [round(v, 4) for v in self.lane[0]] if self.lane else None,
            'crossing': self.planner.crossing,
            'lidar': self._lidar_status(),
            'junction': j.state if j else None,
            'odom': [round(v, 3) for v in self.odom] if odom_fresh else None,
            'held': self.held_line(),
            'heads': self.head_rois(),
            'indicator': self.indicator(),
            'map': self._map_status(),
            'signal': None if self._told(now) is None else [self._told(now)[0], round(self._told(now)[1], 1)],
            'light': NAMES[self.signal.state] if j else None,
            'lamps': self.lamps,
            'stop_seen': self.stop_seen,
            'stop_line': stop_line,
            'net': self.net_seen if self.set.net_check_m else None,
            'near': self.planner.nearest,
            'det': self.log_det,
            'res': [round(v, 3) for v in self.arrived] if self.arrived else None,
        }
        self.log_det = None
        return status


def _rounded(value, digits):
    return None if value is None else round(value, digits)
