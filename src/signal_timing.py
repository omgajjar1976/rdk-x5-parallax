"""The signal timetable the car is sent by the junctions, and what it says about a movement at a moment. Pure (no ROS).

A simplification of the connected-vehicle SPaT message for fixed-time signals: instead of "this phase, ending at ...", each movement's
green windows within a common cycle, which also answers "when will I get green if I arrive in 40 s?" for route planning.

    {"cycle": 56, "amber": 3, "green": {"<junction>|<road driven in on>|<s or l>": [[from_s, to_s], ...]}}

's' covers straight on and right turns (one signal), 'l' left turns and u-turns. The camera stays the authority at the line: this tells
the car what to expect, never to go on its own."""

MIN_CROSS_S = 4.0  # a green with less than this left is no green to plan on: the car would meet the amber


def kind(direction):
    return 'l' if direction in ('l', 'L', 't') else 's'


class SignalTiming:
    def __init__(self, plan):
        self.cycle, self.amber = float(plan['cycle']), float(plan['amber'])
        self.green = {key: sorted((float(a), float(b)) for a, b in windows) for key, windows in plan['green'].items()}

    def _windows(self, junction, road, direction):
        return self.green.get(f'{junction}|{road}|{kind(direction)}')

    def state(self, junction, road, direction, t):
        """-> ('green' | 'amber' | 'red', seconds until it changes) at time t, or None for a movement the timetable does not know."""
        windows = self._windows(junction, road, direction)
        if not windows:
            return None
        u = t % self.cycle
        for a, b in windows:
            if a <= u < b:
                return 'green', b - u
            if b <= u < b + self.amber:
                return 'amber', b + self.amber - u
        return 'red', min((a - u) % self.cycle for a, _ in windows)

    def wait(self, junction, road, direction, t):
        """Seconds a car arriving at time t stands before it can go through: none on a green with MIN_CROSS_S left, else until the next
        green. None for an unknown movement."""
        windows = self._windows(junction, road, direction)
        if not windows:
            return None
        u = t % self.cycle
        if any(a <= u <= b - MIN_CROSS_S for a, b in windows):
            return 0.0
        return min((a - u) % self.cycle for a, _ in windows)

    def expected_wait(self, junction, road, direction):
        """The wait averaged over arriving at any moment: red^2 / (2 cycle), or None for an unknown movement."""
        windows = self._windows(junction, road, direction)
        if not windows:
            return None
        red = self.cycle - sum(b - a for a, b in windows)
        return red * red / (2 * self.cycle)
