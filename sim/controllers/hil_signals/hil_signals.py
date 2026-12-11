"""Lamps of one signalled junction following signal_plan on simulator time, the same timetable SUMO's cars obey.
Heads of the Webots CrossRoadsTrafficLight: pole k has lamps 3k, 3k+1 (straight) and 3k+2 (left). Poles 1 and 3 face group B."""

from controller import Robot

from signal_plan import state

robot = Robot()
lamps = {c: [robot.getDevice(f'{c} light {i}') for i in range(12)] for c in ('red', 'orange', 'green')}
NAME = {'red': 'red', 'amber': 'orange', 'green': 'green'}
shown = [None] * 12
while robot.step(100) != -1:
    t = robot.getTime()
    for i in range(12):
        colour = NAME[state(t, 'B' if (i // 3) % 2 else 'A', 'left' if i % 3 == 2 else 'straight')]
        if colour != shown[i]:
            for c in lamps:
                lamps[c][i].set(c == colour)
            shown[i] = colour
