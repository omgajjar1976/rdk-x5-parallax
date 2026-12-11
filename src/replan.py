"""Replanning while driving. Pure (no ROS). The same logic is in cpp/src/core/replan.cpp.

Where the car is on the map comes from its route and odometer (not from any simulator truth): on the first lane by the distance driven,
later by the distance from the stop line of the junction behind. A new route starts there; the car takes it only if it can: no lane
change, no u-turn, and decided well before the next junction."""

from guidance import Guide
from route_map import Route

DECIDE_BEFORE_M = 20.0  # a new route must be chosen this far before the next junction's line
SWITCH_GAIN_S = 10.0  # for the same destination, change route only for at least this much
LATER, NO_ROUTE = 'later', 'no route'


def position(guide, odometer, last_line):
    """-> (lane, metres along it) the car's rear axle is at, or None without a line behind to measure from."""
    behind = guide.previous()
    if behind is None:
        return guide.route.lanes[0], guide.start_offset + odometer - guide.base
    if last_line is None:
        return None
    return behind.to_lane, max(odometer - last_line - Guide.transit_m(behind), 0.0)


def _rest(route, lane):
    """The route from `lane` on."""
    k = next(i for i, x in enumerate(route.lanes) if x is lane)
    return Route(route.lanes[k:], route.links[k:], 0.0, 0.0)


def replan(
    route_map, guide, odometer, last_line, goal, timing=None, t0=None, speeds=None, allow_change=False, force=False
):
    """goal: (road, metres along it). -> a new Guide to follow from here; None: keep the present one; LATER: ask again further on;
    NO_ROUTE: that goal cannot be reached by the car from here. allow_change: the car can change lanes (a route may have a lane change on a
    road with room for it, never a u-turn), else it keeps its lane. force: take the new route even if the old one is nearly as good."""
    here = position(guide, odometer, last_line)
    if here is None:
        return LATER
    lane, offset = here
    if (
        lane.stop_back_m > 0
        and guide.current() is not None
        and lane.length - lane.stop_back_m - offset < DECIDE_BEFORE_M
    ):
        return LATER
    new = route_map.route(
        lane.id,
        offset,
        goal[0],
        goal[1],
        timing=timing,
        t0=t0,
        speeds=speeds,
        keep_lane=not allow_change,
        no_uturn=True,
    )
    if new is None:
        return NO_ROUTE
    if tuple(goal) == guide.goal and not force:
        old = _rest(guide.route, lane)
        if [x.id for x in old.lanes] == [x.id for x in new.lanes]:
            return None
        if route_map.drive_time(old, offset, goal[1], timing, t0, speeds) - new.cost_s < SWITCH_GAIN_S:
            return None
    return Guide(new, offset, goal[1], base=odometer)
