"""The car's map and route search: roads, lanes, turn connections (map.json from sim/make_map.py), and the cheapest way
from where the car is to a place on a road, lane by lane. Pure (no ROS). The same algorithm is in cpp/src/core/route_map.cpp.

Cost is time: every lane portion takes length / speed; a turn adds a penalty (a left turn gives way, a u-turn is a last resort);
a lane change adds a penalty. With the junctions' timetable a signal adds the wait there (signal_timing.py), and traffic slows a road.
Lanes are numbered from the right (0)."""

import heapq
import json

TURN_COST_S = {'s': 0.0, 'R': 0.5, 'r': 2.0, 'L': 3.0, 'l': 4.0, 't': 30.0}
LANE_CHANGE_COST_S = 4.0
FAR_LANE_COST_S = 1.0  # a turn into the farther lane of the new road: taken only when it leads somewhere better
LANE_CHANGE_MIN_M = 30.0  # a road shorter than this offers no lane change
CHANGE_ROOM_M = (
    32.0  # a lane change on the road the car stands on needs this much road ahead of it before the stop line
)


def along(shape, s):
    """The point s metres along a lane's drawn shape (its ends beyond them)."""
    left = max(s, 0.0)
    for (ax, ay), (bx, by) in zip(shape, shape[1:]):
        d = ((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5
        if left <= d and d > 0:
            return ax + (bx - ax) * left / d, ay + (by - ay) * left / d
        left -= d
    return tuple(shape[-1])


class Lane:
    def __init__(self, d):
        self.id, self.road, self.index = d['id'], d['road'], d['index']
        self.length, self.speed, self.width = d['length'], d['speed'], d['width']
        self.shape, self.start, self.end = d['shape'], d['from'], d['to']  # junction ids at its ends
        self.stop_back_m = d.get('stop_back_m', 0.0)  # the stop line is painted this far before its end (0: none)
        self.heads_s, self.heads_l = (
            d.get('heads_s', ''),
            d.get('heads_l', ''),
        )  # the junction's signal heads from its stop point (signal_map.py): mine = for straight/right, for a left turn


class Connection:
    def __init__(self, d):
        self.to, self.dir, self.via, self.length, self.signalled = (
            d['to'],
            d['dir'],
            d['via'],
            d['length'],
            d['signalled'],
        )
        self.far = d.get(
            'far', False
        )  # a turn into the farther lane: only the ends are drawn, the car makes its own arc


class Route:
    """lanes: the lanes driven, in order (a lane change is two lanes of one road in a row); links: the connection taken
    between consecutive lanes on different roads, None for a lane change."""

    def __init__(self, lanes, links, cost_s, length_m):
        self.lanes, self.links, self.cost_s, self.length_m = lanes, links, cost_s, length_m

    def roads(self):
        out = []
        for lane in self.lanes:
            if not out or out[-1] != lane.road:
                out.append(lane.road)
        return out

    def manoeuvres(self, start_offset=0.0):
        """-> [{'at_m': distance from the start to the junction, 'dir', 'junction', 'signalled', 'from_lane', 'to_lane'}]
        for every junction the route passes, in order. A lane change is {'dir': 'change', 'to_lane'}."""
        out, at = [], -start_offset
        for i, lane in enumerate(self.lanes[:-1]):
            at += lane.length
            link = self.links[i]
            nxt = self.lanes[i + 1]
            if link is None:
                out.append(
                    {
                        'at_m': at,
                        'dir': 'change',
                        'junction': lane.end,
                        'signalled': False,
                        'from_lane': lane.id,
                        'to_lane': nxt.id,
                    }
                )
            else:
                out.append(
                    {
                        'at_m': at,
                        'dir': link.dir,
                        'junction': lane.end,
                        'signalled': link.signalled,
                        'from_lane': lane.id,
                        'to_lane': nxt.id,
                    }
                )
                at += link.length
        return out


class RouteMap:
    def __init__(self, data):
        self.world = data.get('world', '')
        self.lanes = {d['id']: Lane(d) for d in data['lanes']}
        self.next = {lane_id: [] for lane_id in self.lanes}
        for d in data['connections']:
            self.next[d['from']].append(Connection(d))
        self.road_lanes = {}
        for lane in self.lanes.values():
            self.road_lanes.setdefault(lane.road, []).append(lane)
        for lanes in self.road_lanes.values():
            lanes.sort(key=lambda lane: lane.index)
        self.junctions = {j['id']: j for j in data['junctions']}

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls(json.load(f))

    @staticmethod
    def _speed(lane, speeds):
        """The lane's speed: its limit, or what traffic is making on its road if that is less."""
        return min(lane.speed, max(speeds.get(lane.road, lane.speed), 0.3)) if speeds else lane.speed

    @staticmethod
    def _signal_wait(lane, link, arrive, timing, t0):
        """Seconds spent at the signal at the end of `lane` by a car there `arrive` seconds after setting off: with the time it set off
        (t0) the very wait then, without it the average; nothing without a timetable or a signal."""
        if timing is None or not link.signalled:
            return 0.0
        wait = (
            timing.expected_wait(lane.end, lane.road, link.dir)
            if t0 is None
            else timing.wait(lane.end, lane.road, link.dir, t0 + arrive)
        )
        return 0.0 if wait is None else wait

    def _moves(self, lane, arrive=0.0, timing=None, t0=None, speeds=None, keep_lane=False, no_uturn=False):
        """-> [(lane id, connection or None for a lane change, cost of the move incl. the whole next lane)] from the END of lane."""
        out = []
        for link in self.next[lane.id]:
            if (keep_lane or no_uturn) and link.dir == 't':
                continue
            nxt = self.lanes[link.to]
            speed = self._speed(nxt, speeds)
            wait = self._signal_wait(lane, link, arrive, timing, t0)
            penalty = TURN_COST_S.get(link.dir, 5.0) + (FAR_LANE_COST_S if link.far else 0.0)
            out.append((link.to, link, wait + link.length / speed + penalty + nxt.length / speed))
        if lane.length >= LANE_CHANGE_MIN_M and not keep_lane:
            for other in (lane.index - 1, lane.index + 1):
                if 0 <= other < len(self.road_lanes[lane.road]):
                    out.append((self.road_lanes[lane.road][other].id, None, LANE_CHANGE_COST_S))
        return out

    def drive_time(self, route, start_offset, goal_offset, timing=None, t0=None, speeds=None):
        """Seconds the search would charge for `route` as it stands (to compare routes under the same signals and traffic)."""
        total = max(0.0, route.lanes[0].length - start_offset) / self._speed(route.lanes[0], speeds)
        for i, link in enumerate(route.links):
            lane, nxt = route.lanes[i], route.lanes[i + 1]
            if link is None:
                total += LANE_CHANGE_COST_S
            else:
                total += next(
                    extra
                    for to, c, extra in self._moves(lane, total, timing, t0, speeds)
                    if to == nxt.id and c is not None
                )
        return total - (route.lanes[-1].length - goal_offset) / self._speed(route.lanes[-1], speeds)

    def route(
        self,
        start_lane,
        start_offset,
        goal_road,
        goal_offset,
        timing=None,
        t0=None,
        speeds=None,
        keep_lane=False,
        no_uturn=False,
    ):
        """Cheapest Route from `start_lane` at `start_offset` m to `goal_offset` m along road `goal_road` (any lane), or None.
        timing (signal_timing.SignalTiming): count the wait at each signal, for setting off at time t0 (average without t0).
        speeds ({road: m/s}): what traffic is making where that is slower than the limit.
        keep_lane: a route the car can drive as it is - no lane change and no u-turn.

        A search state is (lane, passed): whether a junction has been passed since the start. Lane changes on the start road
        keep it False, so that they cannot hide the way round to a goal behind the car (they are priced to the END of the road)."""
        if start_lane not in self.lanes or goal_road not in self.road_lanes:
            return None
        start = self.lanes[start_lane]
        START = ('#start', False)
        cost, back = {}, {START: None}
        queue = []

        def push(state, total, previous, link):
            if total < cost.get(state, 1e18):
                cost[state] = total
                back[state] = (previous, link)
                heapq.heappush(queue, (total, state))

        remainder = max(0.0, start.length - start_offset) / self._speed(start, speeds)
        start_room = (
            start.length - start.stop_back_m - start_offset
        )  # a lane change here needs room before the stop line
        too_short = no_uturn and start_room < CHANGE_ROOM_M  # (the rule of a car that drives its lane changes itself)
        for to_id, link, extra in self._moves(
            start, remainder, timing, t0, speeds, keep_lane or too_short, no_uturn
        ):
            push((to_id, link is not None), remainder + extra, START, link)
        done = set()
        while queue:
            c, state = heapq.heappop(queue)
            if state in done:
                continue
            done.add(state)
            lane_id, passed = state
            for to_id, link, extra in self._moves(self.lanes[lane_id], c, timing, t0, speeds, keep_lane, no_uturn):
                nxt = (to_id, passed or link is not None)
                if nxt not in done:
                    push(nxt, c + extra, state, link)
        best = None  # (cost to the goal, state, direct)
        for lane in self.road_lanes[goal_road]:
            for passed in (True, False):
                state = (lane.id, passed)
                if state in cost and (passed or start.road != goal_road):
                    reach = cost[state] - (lane.length - goal_offset) / self._speed(lane, speeds)
                    if best is None or reach < best[0]:
                        best = (reach, state, False)
        if (
            start.road == goal_road and goal_offset >= start_offset
        ):  # ahead on the road we are on, no junction in between
            for lane in self.road_lanes[goal_road]:
                changes = abs(lane.index - start.index)
                if changes and (keep_lane or start.length < LANE_CHANGE_MIN_M or too_short):
                    continue
                reach = (goal_offset - start_offset) / self._speed(start, speeds) + changes * LANE_CHANGE_COST_S
                if best is None or reach < best[0]:
                    best = (reach, (lane.id, False), True)
        if best is None:
            return None
        cost_s, goal_state, direct = best
        lanes, links = [], []
        if direct:
            lanes = [start] if goal_state[0] == start_lane else [start, self.lanes[goal_state[0]]]
            links = [] if goal_state[0] == start_lane else [None]
        else:
            at = goal_state
            while at != START:
                lanes.append(self.lanes[at[0]])
                previous, link = back[at]
                links.append(link)
                at = previous
            lanes.append(start)
            lanes.reverse()
            links.reverse()
        # length: the first road from the start, whole roads between, the last up to the goal; a junction adds its turn path
        length, road_of = 0.0, None
        for i, lane in enumerate(lanes):
            if lane.road != road_of:
                length += (lane.length - start_offset) if i == 0 else lane.length
                road_of = lane.road
            if i < len(links) and links[i] is not None:
                length += links[i].length
        length -= lanes[-1].length - goal_offset
        return Route(lanes, links, cost_s, length)
