"""After a turn the camera's lane may take over a few metres past the end of the bend, not only 30 m into the crossing: a path laid from
dead reckoning drifts through a turn that was stopped in (9 Dec: 1-2 m wide a few metres on while the camera saw the lane).   python3 tests/test_handover.py"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from junction import HANDOVER_AFTER_TURN_M, HANDOVER_FROM_M, Crossing  # noqa: E402


def turn_path(side, radius, lead_m=6, after_m=40):
    """East, then a quarter circle (side -1: right, +1: left), then straight on."""
    pts = [(float(i), 0.0) for i in range(lead_m + 1)]
    cx, cy = pts[-1][0], side * radius
    for k in range(1, 25):
        a = (math.pi / 2) * k / 24
        pts.append((cx + radius * math.sin(a), cy - side * radius * math.cos(a)))
    x, y = pts[-1]
    heading = math.pi / 2 * side
    pts += [(x + j * math.cos(heading), y + j * math.sin(heading)) for j in range(1, after_m)]
    return pts


straight = [(float(i), 0.0) for i in range(60)]
assert Crossing._handover_after(straight) == HANDOVER_FROM_M
assert Crossing._handover_after([(0.0, 0.0), (1.0, 0.0)]) == HANDOVER_FROM_M  # too short to tell
bend_end = 6 + 6.0 * math.pi / 2
for side in (-1, 1):
    got = Crossing._handover_after(turn_path(side, 6.0))
    assert bend_end + HANDOVER_AFTER_TURN_M - 0.5 <= got <= bend_end + HANDOVER_AFTER_TURN_M + 0.5, (side, got)
assert (
    Crossing._handover_after(turn_path(-1, 6.0, lead_m=30)) == HANDOVER_FROM_M
)  # a long approach: never later than before
gentle = [(float(i), 0.0) for i in range(20)] + [(20.0 + i * math.cos(0.3), i * math.sin(0.3)) for i in range(1, 40)]
assert Crossing._handover_after(gentle) == HANDOVER_FROM_M  # a bend under 45 degrees keeps the old rule
print('handover after a turn checks passed')
