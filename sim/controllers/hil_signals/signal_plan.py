"""One timetable for the city's signalled junctions, used by the lamps (hil_signals.py), the SUMO net (signals.py) and
scoring.

At each junction group B is the north-south road and group A the east-west road. Times in seconds.
HIL_SIGNALS=short in the environment shortens the cycle from 56 s to 42 s so that test drives stand less at red (town_suite.py)."""

import os

NORMAL = (12, 6, 3, 2)  # straight green, left arrow, amber, all red (so the junction empties)
SHORT = (8, 5, 3, 1)
GREEN_S, LEFT_S, AMBER_S, CLEAR_S = SHORT if os.environ.get('HIL_SIGNALS') == 'short' else NORMAL
# SUMO junction id -> the incoming edges of each group
JUNCTIONS = {
    '16': {'A': ('10', '11'), 'B': ('-4', '5')},
    '17': {'A': ('-7', '0'), 'B': ('-15', '-8')},
}


def phases():
    """-> [(seconds, group, 'straight'|'left', 'green'|'amber'|'red')] for one cycle."""
    out = []
    for kind, green in (('straight', GREEN_S), ('left', LEFT_S)):
        for group in 'AB':
            out += [(green, group, kind, 'green'), (AMBER_S, group, kind, 'amber'), (CLEAR_S, group, kind, 'red')]
    return out


CYCLE_S = sum(p[0] for p in phases())


def state(t, group, kind='straight'):
    """Colour shown to `group` for `kind` at time t."""
    t %= CYCLE_S
    for seconds, g, k, colour in phases():
        if t < seconds:
            return colour if (g, k) == (group, kind) else 'red'
        t -= seconds
    return 'red'
