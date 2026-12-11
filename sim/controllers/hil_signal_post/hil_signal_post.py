"""One signal head on a post (the San Francisco world): its lamps follow signal_plan on simulator time for the road
group given as the controller argument ("A" or "B")."""

import os
import sys

from controller import Robot

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'hil_signals'))
from signal_plan import state  # noqa: E402

group = sys.argv[1] if len(sys.argv) > 1 else 'A'
robot = Robot()
leds = {word: robot.getDevice(f'{word} light') for word in ('red', 'orange', 'green')}
NAME = {'red': 'red', 'amber': 'orange', 'green': 'green'}
shown = None
while robot.step(100) != -1:
    colour = NAME[state(robot.getTime(), group, 'straight')]
    if colour != shown:
        for word, led in leds.items():
            led.set(word == colour)
        shown = colour
