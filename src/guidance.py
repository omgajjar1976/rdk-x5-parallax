"""Turn-by-turn from the map: which junction movement comes next on the route, and its path through the junction in the car's own
frame (x forward from the rear axle, y left), so that the crossing follows the real path, straight or curved. Pure (no ROS).
The same in cpp/src/core/guidance.cpp.

The map is placed on what the car measures: at the stop line the car knows how far ahead the line is and where its lane runs (lane
fit); the map knows how far the lane's end is behind the line (stop_back_m) and the shape of the turn path from there."""

import math

from route_map import Route

FOLLOW_M = 40.0  # the lane after the junction is added to the path this far
TURN_RADIUS_M = (
    7.0  # the tightest turn the guide asks for: 1.3 times what the car can steer (5.5 m: wheelbase 3.0 m, 0.5 rad)
)
RIGHT_TURN_RADIUS_M = 6.0  # a right turn passes its corner closely: with 7 m the car's side ran over the corner kerb (tests/test_right_turn.py)
TURN_MIN_ANGLE = math.radians(45)  # smaller turns keep the map's own path
POSE_WINDOW_M = (
    5.0,
    30.0,
)  # lane fits taken this far before the line tell where the car stands in its lane; nearer ones are spoiled by
# the paint across the lane and the bonnet (heading read -0.07 rad at a line where the car pointed true: it turned the map's path 4 degrees)


class LanePose:
    """Where the car stands in its lane for placing the map's path: the median of the camera's lane fits (offset c0, heading c1) from the
    approach to the line, between POSE_WINDOW_M before it."""

    KEPT = 80
    EVERY_M = 0.5  # one sample per this much driving: a car standing in the window (behind a lead car, 25 s) adds none, not hundreds of near-equal ones

    def __init__(self):
        self.fits = []
        self.last = None  # to_line_m of the last sample

    def see(self, to_line_m, fit, pose=None):
        """to_line_m: from the rear axle to the line; fit: (c0, c1, c2, half) as the camera measured; pose: the rear axle's (x, y, heading)
        in the odometry frame then, or None."""
        if POSE_WINDOW_M[0] <= to_line_m <= POSE_WINDOW_M[1] and (
            self.last is None or abs(to_line_m - self.last) >= self.EVERY_M
        ):
            self.fits = (self.fits + [(fit[0], fit[1], pose)])[-self.KEPT :]
            self.last = to_line_m

    def clear(self):
        self.fits, self.last = [], None

    def fit(self, latest, pose=None):
        """latest: the newest fit, used while no fit has been taken in the window; pose: the rear axle's now. -> (c0, c1, c2, half) with the
        median offset and heading, each sample first carried to the present pose: it is a line on the road, not on the car."""
        if not self.fits:
            return latest
        c0, c1 = (sorted(v)[len(v) // 2] for v in zip(*(self._carried(a, b, then, pose) for a, b, then in self.fits)))
        return (c0, c1, latest[2], latest[3])

    @staticmethod
    def _carried(c0, c1, then, now):
        """The line y = c0 + c1 x seen at pose `then`, as seen at pose `now`; without both poses, as it was."""
        if then is None or now is None:
            return c0, c1
        px, py = (
            then[0] - math.sin(then[2]) * c0,
            then[1] + math.cos(then[2]) * c0,
        )  # a point of the line, in the odometry frame
        c, s = math.cos(now[2]), math.sin(now[2])
        x, y = c * (px - now[0]) + s * (py - now[1]), -s * (px - now[0]) + c * (py - now[1])
        slope = math.tan(then[2] + math.atan(c1) - now[2])
        return y - x * slope, slope


class Step:
    """One junction movement of the route."""

    def __init__(self, lane, link, to_lane):
        self.lane, self.link, self.to_lane = lane, link, to_lane
        self.dir, self.signalled = link.dir, link.signalled


class Guide:
    def __init__(self, route, start_offset=0.0, goal_offset=0.0, base=0.0):
        """start_offset: metres from the start of the first lane to the car's rear axle. goal_offset: metres from the start of the
        destination road to where the rear axle is to stop. base: the odometer when the car was at start_offset (a route planned on the way)."""
        self.steps = [
            Step(route.lanes[i], link, route.lanes[i + 1]) for i, link in enumerate(route.links) if link is not None
        ]
        self.index = 0
        self.start_offset, self.goal_offset, self.base = start_offset, goal_offset, base
        self.route, self.goal = route, (route.lanes[-1].road, goal_offset)

    def goal_position(self, last_line):
        """Where the destination is, metres on the odometer (the rear axle there), or None before the last junction movement is made or
        when there is no line behind to measure from. last_line: as for expected_line."""
        if not self.arrived():
            return None
        behind = self.previous()
        if behind is None:
            return self.base + self.goal_offset - self.start_offset
        if last_line is None:
            return None
        return last_line + Guide.transit_m(behind) + self.goal_offset

    def previous(self):
        """The junction movement just made, or None before the first."""
        return self.steps[self.index - 1] if self.index > 0 else None

    def expected_line(self, odometer, last_line):
        """Where the map puts the stop line of the next junction, metres on the odometer, or None (no signalled junction ahead, or no line
        behind to measure from). odometer: the car's rear axle now. last_line: the line of the junction just behind, from the same odometer.
        From where the route started, or on from the line behind: to its lane's end, through the junction, along this lane."""
        step = self.current()
        if step is None or step.lane.stop_back_m <= 0:
            return None
        to_line = step.lane.length - step.lane.stop_back_m  # from the start of this lane
        behind = self.previous()
        if behind is None:
            return self.base + to_line - self.start_offset
        if last_line is None:
            return None
        return last_line + Guide.transit_m(behind) + to_line

    def change_needed(self, lane):
        """The lane the route moves to on the road the car is on (`lane`), or None when the route keeps that lane."""
        lanes = self.route.lanes
        for k, x in enumerate(lanes):
            if x is lane:
                return (
                    lanes[k + 1]
                    if k < len(self.route.links) and self.route.links[k] is None and k + 1 < len(lanes)
                    else None
                )
        return None

    def after_change(self, target, offset, odometer):
        """The same route from `target` on, once the car has changed lanes: `offset` metres along it, at odometer `odometer`."""
        k = next(i for i, x in enumerate(self.route.lanes) if x is target)
        rest = Route(self.route.lanes[k:], self.route.links[k:], self.route.cost_s, self.route.length_m)
        return Guide(rest, offset, self.goal_offset, base=odometer)

    def current(self):
        """The next junction movement, or None when the route has no more (the destination is on this road)."""
        return self.steps[self.index] if self.index < len(self.steps) else None

    def advance(self):
        """The junction just crossed is done."""
        self.index += 1

    def arrived(self):
        return self.index >= len(self.steps)

    @staticmethod
    def _heading(shape, arc, s):
        """Heading of the lane's drawn shape at arc length s (a 4 m stretch around it)."""

        def at(t):
            t = min(max(t, 0.0), arc[-1])
            for i in range(1, len(shape)):
                if arc[i] >= t:
                    f = (t - arc[i - 1]) / ((arc[i] - arc[i - 1]) or 1.0)
                    return shape[i - 1][0] + (shape[i][0] - shape[i - 1][0]) * f, shape[i - 1][1] + (
                        shape[i][1] - shape[i - 1][1]
                    ) * f
            return shape[-1]

        a, b = at(s - 2.0), at(s + 2.0)
        return math.atan2(b[1] - a[1], b[0] - a[0])

    @staticmethod
    def _anchor(lane):
        """-> (stop point, the lane's heading there, index of the first shape point beyond it): the map is anchored at the STOP POINT."""
        shape = [tuple(p) for p in lane.shape]
        arc = [0.0]
        for a, b in zip(shape, shape[1:]):
            arc.append(arc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        s_stop = max(0.0, arc[-1] - lane.stop_back_m)

        def at(s):  # the point and the index of the first shape point beyond it
            for i in range(1, len(shape)):
                if arc[i] >= s:
                    f = (s - arc[i - 1]) / ((arc[i] - arc[i - 1]) or 1.0)
                    return (
                        shape[i - 1][0] + (shape[i][0] - shape[i - 1][0]) * f,
                        shape[i - 1][1] + (shape[i][1] - shape[i - 1][1]) * f,
                    ), i
            return shape[-1], len(shape)

        stop, beyond = at(s_stop)
        back, ahead = at(max(0.0, s_stop - 2.0))[0], at(min(arc[-1], s_stop + 2.0))[0]
        return stop, math.atan2(ahead[1] - back[1], ahead[0] - back[0]), beyond

    @staticmethod
    def transit_m(step):
        """Metres the car drives from this lane's stop point to the start of the lane after the junction (as if on its centre line): the
        way it drives, so an arc through a tight turn counts as the arc, not as the longer path the map draws."""
        stop, yaw_map, _ = Guide._anchor(step.lane)
        driven = Guide.turn_path(step, stop, yaw_map)
        if driven is None:
            return step.lane.stop_back_m + step.link.length
        points, end = driven
        along = sum(math.dist(a, b) for a, b in zip(points[:end], points[1 : end + 1]))
        out, d = (
            step.to_lane.shape,
            (points[end][0] - step.to_lane.shape[0][0], points[end][1] - step.to_lane.shape[0][1]),
        )
        heading = (out[1][0] - out[0][0], out[1][1] - out[0][1])
        return along - (d[0] * heading[0] + d[1] * heading[1]) / math.hypot(
            *heading
        )  # less how far into the next lane the arc ends

    @staticmethod
    def turn_path(step, stop, yaw_map):
        """The way through a junction the car can drive, or None to keep the map's own path. A junction's drawn turn can be tighter than the
        car steers (a right turn from the outer lane of a 21.5 m junction: 2.7 m radius, the car's tightest 5.5 m): followed anyway the
        car runs wide and ends 2-3 m off its lane. So a full turn tighter than TURN_RADIUS_M on average is replaced by an arc of that
        radius tangent to both lanes: ([(x, y)] from the stop point onto the lane after the junction in the map's frame, the index of the
        arc's last point), or None."""
        link, lane_out = step.link, step.to_lane
        if link.dir not in ('r', 'l') or len(lane_out.shape) < 2 or len(link.via) < 2:
            return None
        d2 = (lane_out.shape[1][0] - lane_out.shape[0][0], lane_out.shape[1][1] - lane_out.shape[0][1])
        yaw_out = math.atan2(d2[1], d2[0])
        turned = math.atan2(math.sin(yaw_out - yaw_map), math.cos(yaw_out - yaw_map))
        tightest = RIGHT_TURN_RADIUS_M if link.dir == 'r' else TURN_RADIUS_M
        if abs(turned) < TURN_MIN_ANGLE or (not link.far and link.length / abs(turned) >= tightest):
            return None  # a gentle turn, or one whose drawn path is wide enough already
        d1, d2 = (math.cos(yaw_map), math.sin(yaw_map)), (math.cos(yaw_out), math.sin(yaw_out))
        out0 = lane_out.shape[0]
        cross = d1[0] * d2[1] - d1[1] * d2[0]
        ahead = (
            (out0[0] - stop[0]) * d2[1] - (out0[1] - stop[1]) * d2[0]
        ) / cross  # metres from the stop point to the corner of the two lanes
        radius = min(tightest, ahead / math.tan(abs(turned) / 2)) if ahead > 0 else 0.0
        if radius < 3.0:
            return None
        tangent = radius * math.tan(abs(turned) / 2)
        corner = (stop[0] + ahead * d1[0], stop[1] + ahead * d1[1])
        start = (corner[0] - tangent * d1[0], corner[1] - tangent * d1[1])
        side = 1.0 if turned > 0 else -1.0  # the arc's centre is to the left of a left turn
        centre = (start[0] - side * radius * d1[1], start[1] + side * radius * d1[0])
        steps = max(4, int(abs(turned) * radius / 1.0))
        arc = []
        for k in range(steps + 1):
            a = turned * k / steps
            vx, vy = start[0] - centre[0], start[1] - centre[1]
            arc.append(
                (centre[0] + vx * math.cos(a) - vy * math.sin(a), centre[1] + vx * math.sin(a) + vy * math.cos(a))
            )
        end = arc[-1]
        beyond = [tuple(p) for p in lane_out.shape if (p[0] - end[0]) * d2[0] + (p[1] - end[1]) * d2[1] > 0]
        return [tuple(stop), *arc, *beyond], len(arc)

    @staticmethod
    def map_fit(step, line_x, fit):
        """The car's lane fit with the lane's CURVATURE taken from the map. The camera fit gives where the car stands in its lane (c0) and
        how it is turned (c1); its curvature c2 is noise on a straight lane (-0.004 turned a straight junction 2.5 degrees at the stop
        line, 93 m on it was 4 m off), but the map knows the lane's shape: the heading change between the car and the stop point."""
        lane = step.lane
        shape = [tuple(p) for p in lane.shape]
        arc = [0.0]
        for a, b in zip(shape, shape[1:]):
            arc.append(arc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        s_stop = max(0.0, arc[-1] - lane.stop_back_m)
        turned = Guide._heading(shape, arc, s_stop) - Guide._heading(shape, arc, max(0.0, s_stop - line_x))
        turned = math.atan2(math.sin(turned), math.cos(turned))
        return (fit[0], fit[1], turned / (2.0 * max(line_x, 1.0)), fit[3])

    @staticmethod
    def path(step, line_x, fit):
        """-> ([(x, y)] in the car frame, half lane width after the junction): from the car along its own lane to the stop point,
        on along the lane to its end, through the junction and on along the next lane. line_x: the stop line ahead of the rear axle
        (m); fit: the lane the car stands in (c0, c1, c2, half).

        The map is anchored at the STOP POINT (stop_back_m before the lane's end), where the car measured its lane: the last metres
        of a lane's drawn shape may kink and must not turn the whole junction."""
        fit = Guide.map_fit(step, line_x, fit)
        shape = [tuple(p) for p in step.lane.shape]
        stop, yaw_map, beyond = Guide._anchor(step.lane)
        c0, c1, c2 = fit[0], fit[1], fit[2]
        y_stop = c0 + c1 * line_x + c2 * line_x**2
        turn = math.atan(c1 + 2 * c2 * line_x) - yaw_map  # how the map must be turned to lie on the car's measured lane
        cos_t, sin_t = math.cos(turn), math.sin(turn)
        driven = Guide.turn_path(step, stop, yaw_map)
        if driven is not None:  # a turn too tight for the car: an arc it can steer, on to the lane after the junction
            points = driven[0]
        else:
            points = [stop] + shape[beyond:] + [tuple(p) for p in step.link.via]
            follow, travelled = step.to_lane.shape, 0.0
            for a, b in zip(follow, follow[1:]):
                points.append(tuple(b))
                travelled += math.hypot(b[0] - a[0], b[1] - a[1])
                if travelled >= FOLLOW_M:
                    break
        out = [
            (float(x), c0 + c1 * x + c2 * x**2) for x in range(0, int(line_x))
        ]  # the car's own lane up to the stop point
        for p in points:
            q = (p[0] - stop[0], p[1] - stop[1])
            car = (line_x + cos_t * q[0] - sin_t * q[1], y_stop + sin_t * q[0] + cos_t * q[1])
            if not out or math.hypot(car[0] - out[-1][0], car[1] - out[-1][1]) > 0.05:
                out.append(car)
        return out, step.to_lane.width / 2
