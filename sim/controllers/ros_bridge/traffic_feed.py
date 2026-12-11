"""A traffic service for the simulated town, standing in for a real one (the car's own sensors see only what is near): from where the other
vehicles are, which roads are blocked. Sent to the car as {road: metres per second} on /v2x/traffic. Pure (no Webots, no ROS).

Blocked: a vehicle standing for BLOCKED_AFTER_S more than QUEUE_M short of its lane's end - a queue at a red light stands at the end."""

import math

BLOCKED_AFTER_S, QUEUE_M = 10.0, 25.0
STILL_MPS, BLOCKED_MPS = 0.5, 0.3
LANE_HALF_M = 2.7


class TrafficFeed:
    def __init__(self, lanes):
        """lanes: the car map's lanes ({'road', 'shape'}); the town's are straight."""
        self.lanes = [(lane['road'], lane['shape'][0], lane['shape'][-1]) for lane in lanes]
        self.was = {}  # vehicle -> (x, y, t, standing since or None)

    def _road(self, x, y):
        """-> (road, metres to the lane's end) of the lane at (x, y), or None (in a junction or off the roads)."""
        for road, (ax, ay), (bx, by) in self.lanes:
            length = math.hypot(bx - ax, by - ay)
            along = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / length
            if 0.0 <= along <= length and abs((x - ax) * (by - ay) - (y - ay) * (bx - ax)) / length < LANE_HALF_M:
                return road, length - along
        return None

    def update(self, vehicles, t):
        """vehicles: {id: (x, y)} now. -> {road: m/s} of the blocked roads."""
        seen, blocked = {}, {}
        for vehicle, (x, y) in vehicles.items():
            before = self.was.get(vehicle)
            since = None
            if (
                before is not None
                and t > before[2]
                and math.hypot(x - before[0], y - before[1]) / (t - before[2]) < STILL_MPS
            ):
                since = before[3] if before[3] is not None else before[2]
            seen[vehicle] = (x, y, t, since)
            if since is not None and t - since >= BLOCKED_AFTER_S:
                where = self._road(x, y)
                if where is not None and where[1] > QUEUE_M:
                    blocked[where[0]] = BLOCKED_MPS
        self.was = seen
        return blocked
