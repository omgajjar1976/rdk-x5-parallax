"""The turn indicator: on from 30 m before the stop line of a turn until the crossing is done, off for straight on.   python3 tests/test_indicator.py"""

import os
import sys
from types import SimpleNamespace as N

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from driver import Driver  # noqa: E402
from junction import Stage  # noqa: E402


def ask(direction, stage, to_line=10.0):
    j = N(state=stage, odo=0.0, approach=N(remaining=lambda odo: to_line))
    step = None if direction is None else N(dir=direction)
    return Driver.indicator(N(junction=j, guide=N(current=lambda: step)))


assert ask('l', Stage.APPROACH, 31.0) == 'off' and ask('l', Stage.APPROACH, None) == 'off'
assert ask('l', Stage.APPROACH, 29.0) == 'left' and ask('R', Stage.WAITING) == 'right' and ask('r', Stage.CROSSING) == 'right'
assert ask('s', Stage.CROSSING) == 'off' and ask(None, Stage.WAITING) == 'off' and ask('l', Stage.DONE) == 'off'
print('indicator checks passed')
