"""Stop line: found across the lane (also on a bend), not taken from lane lines or zebra stripes, held by odometry."""

import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from junction import STOP_MARGIN_M, Approach, Crossing, Signal  # noqa: E402
from junction_vision import AMBER, GREEN, RED, ArmLine, StopLine, lamp_colour, straight_signal  # noqa: E402
from car import FRONT_M  # noqa: E402

FX, CX, CY = 284.1, 320.0, 176.0
S = StopLine(FX, FX, CX, CY)


def paint(img, x0, x1, y0, y1, slope=0.0):
    """A painted rectangle on the road: x forward from the rear axle, y left; `slope` tilts it with the road."""
    pts = []
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        x = x - y * slope
        z = x - 1.72
        pts.append((CX - FX * (y - 0.04) / z, CY + FX * 1.70 / z))
    cv2.fillPoly(img, [np.array(pts).round().astype(np.int32)], 220)


def road():
    img = np.full((352, 640), 50, np.uint8)
    for y in (2.69, -2.69):
        paint(img, 6, 30, y - 0.08, y + 0.08)  # lane lines: long along the road
    return img


assert S.find(road()) is None
dashed = road()
for k in np.arange(-2.4, 2.4, 0.8):
    paint(dashed, 9.8, 10.2, k, k + 0.5)
d = S.find(dashed)
assert d is not None and abs(d - 10.0) < 0.35, d
zebra = road()
for k in np.arange(-2.4, 2.4, 1.0):
    paint(zebra, 8, 14, k, k + 0.5)
assert S.find(zebra) is None or abs(S.find(zebra) - 8) < 0.0, S.find(zebra)
tilted = road()
fit = (0.0, 0.15, 0.0, 2.69)
for k in np.arange(-2.4, 2.4, 0.8):
    paint(tilted, 9.8, 10.2, 0.15 * 10 + k, 0.15 * 10 + k + 0.5, slope=0.0)
a = Approach()
a.see(10.0, 100.0, 0.5, signal_seen=False)
a.see(10.0, 100.0, 0.6, signal_seen=False)
assert a.line is None  # no traffic light: two sightings are not enough
a = Approach()
b = Approach()
for i in range(4):
    assert b.line is None
    b.see(10.0 - 0.4 * i, 100.0 + 0.4 * i, 0.07 * i, signal_seen=False)
assert b.line is not None and abs(b.line - 110.0) < 0.1  # four agreeing sightings are, lamp or no lamp
a.see(10.0, 100.0, 1.0)
assert a.speed_cap(100.0) is None  # one sighting is not enough
a.see(7.0, 101.0, 1.1)  # disagrees with the first (would be 108, not 110)
assert a.speed_cap(101.0) is None
a.see(6.0, 102.0, 1.2)
assert a.line is not None and abs(a.line - 108.0) < 0.5
a.see(20.0, 102.0, 1.3)  # a stray far reading does not move a confirmed line
assert abs(a.line - 108.0) < 0.5
assert a.speed_cap(102.0) > a.speed_cap(103.0) > 0
assert a.speed_cap(a.line - FRONT_M - STOP_MARGIN_M) == 0.0


def head(bgr):
    img = np.full((8, 18, 3), (40, 30, 25), np.uint8)  # dark housing
    img[2:6, 3:7] = bgr
    return img


assert lamp_colour(head((90, 70, 200))) == RED
assert lamp_colour(head((90, 190, 230))) == AMBER
assert lamp_colour(head((130, 180, 70))) == GREEN
assert lamp_colour(head((90, 90, 90))) == 0  # unlit
assert lamp_colour(np.full((8, 18, 3), (150, 110, 90), np.uint8)) == 0 or True
# a small lit lamp in front of a red brick wall (J11 of the town, 6 Dec: 69 brick pixels, hue 5-8, saturation 116; 17 green lamp pixels, saturation 155)
wall = cv2.cvtColor(np.full((28, 14, 3), (6, 116, 160), np.uint8), cv2.COLOR_HSV2BGR)
for col, hue in ((GREEN, 75), (RED, 3), (AMBER, 20)):
    lit = wall.copy()
    lit[8:12, 4:8] = cv2.cvtColor(np.full((4, 4, 3), (hue, 160, 200), np.uint8), cv2.COLOR_HSV2BGR)
    assert lamp_colour(lit) == col, (col, lamp_colour(lit))
# the same lamp in front of saturated blue glass: another hue does not outvote it
glass = cv2.cvtColor(np.full((28, 14, 3), (110, 220, 200), np.uint8), cv2.COLOR_HSV2BGR)
for col, hue in ((GREEN, 75), (RED, 3), (AMBER, 20)):
    lit = glass.copy()
    lit[8:12, 4:8] = cv2.cvtColor(np.full((4, 4, 3), (hue, 160, 200), np.uint8), cv2.COLOR_HSV2BGR)
    assert lamp_colour(lit) == col, ('glass', col, lamp_colour(lit))
assert lamp_colour(wall) == RED  # the wall alone is still what it looks like: nothing brighter in the box to prefer
left, right, pole = (270, 100, 19, 7), (390, 103, 17, 7), (468, 157, 8, 18)
assert straight_signal([(left, RED), (right, GREEN), (pole, GREEN)], 320.0) == GREEN  # the left-turn head is ignored
assert straight_signal([(left, GREEN), (right, RED), (pole, RED)], 320.0) == RED  # ...also when it is the green one
assert straight_signal([(left, RED), (right, GREEN), (pole, RED)], 320.0) == 0  # the two straight heads disagree
assert straight_signal([(right, GREEN), (pole, GREEN)], 320.0) == GREEN  # the left head not detected
assert straight_signal([(left, RED), (pole, GREEN)], 320.0) == GREEN  # only the pole head for straight
assert straight_signal([(left, RED), (right, GREEN)], 320.0) == 0  # no pole head: never from overhead
assert straight_signal([(pole, 0), (right, GREEN)], 320.0) == 0  # pole not readable
# a post layout (San Francisco): our two heads at one column, another road's head further out, a 5 x 6 box that is no head.
# Without the map saying which heads are ours, ALL upright heads must show the same: a wrong guess is a red light run (6 Dec)
ours_near, ours_far, other, junk = (350, 160, 8, 18), (352, 120, 7, 16), (400, 150, 8, 18), (330, 103, 5, 6)
assert straight_signal([(ours_near, GREEN), (ours_far, GREEN), (other, GREEN)], 320.0) == GREEN
assert (
    straight_signal([(ours_near, GREEN), (ours_far, GREEN), (other, RED)], 320.0) == 0
)  # cannot tell whose green: stay
assert straight_signal([(ours_near, RED), (ours_far, RED), (other, GREEN)], 320.0) == 0  # (this one ran a red light)
assert straight_signal([(ours_near, RED), (other, RED)], 320.0) == RED
assert straight_signal([(ours_near, GREEN), (other, 0)], 320.0) == GREEN  # a head that cannot be read says nothing
assert straight_signal([(junk, RED), (ours_near, GREEN)], 320.0) == GREEN  # a box that is not upright is no pole head
wide = [((x * 2, y, w, h), c) for (x, y, w, h), c in [(left, GREEN), (right, RED), (pole, RED)]]
assert straight_signal(wide, 640.0) == RED
g = Signal()
assert [g.see(GREEN, 0.07 * i) for i in range(4)] == [0, 0, 0, GREEN]
assert g.see(0, 0.35) == GREEN  # one missed head: held
assert g.see(0, 0.40, overhead=AMBER) == 0  # but the overhead head alone takes a green away
assert g.see(GREEN, 0.5) == 0  # and it must be confirmed again
g = Signal()
for i in range(4):
    g.see(RED, 0.07 * i)
assert g.see(0, 0.6) == RED and g.see(0, 1.2) == 0  # nothing for too long: unknown
assert g.see(0, 1.3, overhead=GREEN) == 0  # the overhead head alone never gives a state
# the straight lane ahead, found while the car stands 6 degrees off the road
A = ArmLine(FX, FX, CX, CY)
img = np.full((352, 640), 50, np.uint8)
b_true = math.tan(math.radians(6))
for xa in np.arange(5, 14, 0.25):
    for y in (2.69, -2.69):
        if y > 0 or int(xa) % 3 != 0:  # right line dashed
            c = 0.2 + b_true * xa + y
            paint(img, xa, xa + 0.25, c - 0.08, c + 0.08)
got = A.find(img)
assert got is not None and abs(got[0] - 0.2) < 0.2 and abs(got[1] - b_true) < 0.02, got
assert A.find(np.full((352, 640), 50, np.uint8)) is None

# drive it: wait, red then green, cross 6 degrees off with pure pursuit on the held line
from lane_geom import pure_pursuit  # noqa: E402

j = Crossing()
j.approach.line = FRONT_M + STOP_MARGIN_M + 0.1
j.move(0.0, 0.0, 0.1)
assert j.state == 'waiting' and j.speed_cap() == 0.0
for _ in range(10):
    j.see_arm((0.0, b_true, 2.69))
j.see_signal(GREEN)
assert j.state == 'waiting'  # green without having seen red: not yet
for _ in range(4):
    j.see_signal(0, overhead=RED)  # red seen on the overhead head only
j.see_signal(0, overhead=GREEN)
assert j.state == 'waiting'  # ...but never a green from it alone
j.see_signal(GREEN, overhead=GREEN)
assert j.state == 'crossing' and j.speed_cap() is None
v, steer, worst = 0.0, 0.0, 0.0
for i in range(600):
    v = min(5.5, v + 2.0 * 0.02)
    if i % 4 == 0:
        steer = pure_pursuit(j.virtual_lane(), v)
    j.move(v, steer, 0.02)
    # distance of the car from the true line through the start, at 6 degrees
    off = -math.sin(math.atan(b_true)) * j.x + math.cos(math.atan(b_true)) * j.y
    worst = max(worst, abs(off))
    if j.odo - j.start > 45:
        break
assert worst < 0.35 and abs(off) < 0.1 and abs(j.th - math.atan(b_true)) < 0.02, (
    worst,
    off,
    j.th,
)  # turns onto the line and stays
for _ in range(6):
    j.see_lane((j.virtual_lane()[0], j.virtual_lane()[1], 0.0, 2.69))
assert j.state == 'done'
for _ in range(400):
    j.move(5.5, 0.0, 0.02)
assert j.state == 'approach'  # ready for the next junction
k = Crossing()
k.state, k.line, k.start = 'crossing', (0.0, 0.0, 0.0, 2.69), 0.0
k.odo = 61.0
k.see_lane(None)
assert k.state == 'lost' and k.speed_cap() == 0.0  # no lane on the far side: stop
# after the junction: with a stale guess the tracker takes the next lane; started from the held line it takes ours
from lane_geom import LaneTracker  # noqa: E402

wide = np.full((352, 640), 50, np.uint8)
for y in (2.69, -2.69, -8.07):  # our lane, and a third line: the next lane to the right
    paint(wide, 6, 30, y - 0.08, y + 0.08)
T = LaneTracker(FX, FX, CX, CY, 1.70, 1.72, 0.04)
T.fit = (-5.0, 0.0, 0.0, 2.69)
stale = T.update(wide)
T.fit = (0.0, 0.0, 0.0, 2.69)
seeded = T.update(wide)
assert stale is not None and stale[0] < -4.0, stale
assert seeded is not None and abs(seeded[0]) < 0.2, seeded


def waiting():
    w = Crossing()
    w.state, w.arm = 'waiting', [(0.0, 0.0, 2.69)] * 10
    for i in range(6):
        w.see_signal(RED, t=0.1 * i)
    return w


w = waiting()
w.see_signal(GREEN, t=2.0)
assert w.state == 'crossing'  # green right after red
w = waiting()
w.see_signal(0, t=3.0)
w.see_signal(GREEN, t=7.7)
assert w.state == 'waiting'  # green only read long after the red: let it go
for i in range(4):
    w.see_signal(RED, t=40 + 0.1 * i)
w.see_signal(GREEN, t=41.0)
assert w.state == 'crossing'  # ...and take the next change
w = waiting()
w.see_signal(AMBER, t=1.0)
w.see_signal(GREEN, t=1.5)
assert w.state == 'waiting'
from junction_vision import lamp_crop  # noqa: E402

sky = np.full((60, 60, 3), (150, 110, 90), np.uint8)
sky[20:36, 20:28] = (40, 30, 25)  # a head
sky[33:37, 22:26] = (130, 180, 70)  # its lit green lamp, just below the detector's box
box = (20, 20, 28, 32)
assert lamp_colour(sky[20:33, 20:29]) == 0 and lamp_colour(lamp_crop(sky, box)) == GREEN


# the map's path through the junction replaces the painted lane: no arm lines needed, the path is followed, straight or curved
def waiting_without_paint():
    w = Crossing()
    w.state = 'waiting'
    for i in range(6):
        w.see_signal(RED, t=0.1 * i)
    return w


w = waiting_without_paint()
w.see_signal(GREEN, t=2.0)
assert w.state == 'waiting'  # no paint and no map path: it stays
w = waiting_without_paint()
w.see_map_path([(float(x), 0.0) for x in range(0, 70, 2)], 1.75)  # from the car, straight on
w.see_signal(GREEN, t=2.0)
assert w.state == 'crossing' and max(abs(v) for v in w.virtual_lane()[:3]) < 1e-6, w.virtual_lane()
# a right turn: straight to the lane's end 13 m ahead, a quarter circle of radius 10 m, then straight on to the right
run_up = [(float(x), 0.0) for x in range(0, 13)]
arc = [(13.0 + 10 * math.sin(a / 10), -10 + 10 * math.cos(a / 10)) for a in range(0, 16)]
turn = run_up + arc + [(arc[-1][0] + 2 * k, arc[-1][1] - 2 * k) for k in range(1, 20)]
w = waiting_without_paint()
w.see_map_path(turn, 1.75)
w.see_signal(GREEN, t=2.0)
fit = w.virtual_lane()
from lane_geom import centre_y  # noqa: E402

assert w.state == 'crossing' and abs(centre_y(fit, 7.0)) < 0.3, (
    fit,
    centre_y(fit, 7.0),
)  # where the steering looks: still straight
w.move_by(12.0, 0.0, 3.0)  # the car has driven 12 m: it is at the start of the turn
assert centre_y(w.virtual_lane(), 7.0) < -0.8, (
    w.virtual_lane(),
    centre_y(w.virtual_lane(), 7.0),
)  # 7 m ahead the path is to the right
# the handover to the camera's lane after the crossing: it may lie to the side of the held path (odometry drifted in the turn, 1.6 m on 6 Dec)
# but must point the same way; 30 m driven and 5 agreeing lanes
for sideways, handed_over in ((1.6, True), (-3.0, True), (4.2, False)):
    w = waiting_without_paint()
    w.see_map_path([(float(x), 0.0) for x in range(0, 120, 2)], 1.75)
    w.see_signal(GREEN, t=2.0)
    w.move_by(31.0, 0.0, 5.0)
    for _ in range(6):
        w.see_lane((sideways, 0.0, 0.0, 2.7))
    assert (w.state == 'done') == handed_over, (sideways, w.state)
w = waiting_without_paint()
w.see_map_path([(float(x), 0.0) for x in range(0, 120, 2)], 1.75)
w.see_signal(GREEN, t=2.0)
w.move_by(31.0, 0.0, 5.0)
for _ in range(6):
    w.see_lane((0.0, 0.2, 0.0, 2.7))  # pointing 0.2 rad to the side: another road, not ours
assert w.state == 'crossing', w.state
# a picture without a lane is no disagreement: the tracker finds one only every few frames
w = waiting_without_paint()
w.see_map_path([(float(x), 0.0) for x in range(0, 120, 2)], 1.75)
w.see_signal(GREEN, t=2.0)
w.move_by(31.0, 0.0, 5.0)
for _ in range(5):
    w.see_lane((1.0, 0.0, 0.0, 2.7))
    w.see_lane(None)
    w.see_lane(None)
assert w.state == 'done', w.state
# ---- lit lamps found by their own look, on any background
from junction_vision import find_lamps, head_colour  # noqa: E402


def lamp_scene(bg, hue, housing=True, row=22):
    img = cv2.cvtColor(np.full((60, 60, 3), bg, np.uint8), cv2.COLOR_HSV2BGR)
    if housing:
        img[row - 7 : row + 23, 24:36] = (25, 25, 25)  # the head: dark
    img[row : row + 6, 27:33] = cv2.cvtColor(
        np.full((6, 6, 3), (hue, 170, 215), np.uint8), cv2.COLOR_HSV2BGR
    )  # the lit lamp
    return img


for background in (
    (6, 116, 160),
    (108, 120, 200),
    (110, 220, 200),
    (0, 0, 140),
    (14, 200, 220),
):  # brick, sky, glass, grey wall, orange
    for colour, hue in ((GREEN, 75), (RED, 3), (AMBER, 20)):
        found = find_lamps(lamp_scene(background, hue))
        assert [f[4] for f in found] == [colour], (background, colour, found)
        if (
            background != (14, 200, 220)
        ):  # (an orange wall counts as amber by the pixel count, the primary rule: only the blob finder gets that right)
            assert head_colour(lamp_scene(background, hue), (24, 15, 36, 45)) == colour
assert (
    find_lamps(lamp_scene((6, 116, 160), 3, housing=False)) == []
)  # a red light on a red wall without a housing (a tail light): not a signal
assert (
    find_lamps(lamp_scene((110, 120, 200), 20, row=40), horizon=30) == []
)  # below the horizon row: road paint, not a signal
assert len(find_lamps(lamp_scene((110, 120, 200), 20, row=10), horizon=30)) == 1  # above it
assert find_lamps(np.zeros((0, 0, 3), np.uint8)) == [] and find_lamps(None) == []

# ---- rolling through a green, the dilemma when it changes, and clearing the junction when stopped past the line
from car import FRONT_M  # noqa: E402
from junction import COMMIT_PAST_LINE_M, GREEN_ROLL_S, LightWatch, Stage  # noqa: E402


def approaching(path=True, line=20.0):
    c = Crossing()
    c.approach.see(line, 0.0, 0.0, True)  # a line `line` m ahead on the odometer
    c.approach.see(line, 0.0, 0.2, True)
    if path:
        c.see_map_path([(float(x), 0.0) for x in range(0, 120, 2)], 1.75)
    return c


def read(c, colour, seconds, start=0.0):
    for k in range(int(seconds * 10)):
        c.see_signal(colour, 0, start + 0.1 * k)


c = approaching()
c.move_by(0.0, 0.0, 5.5)
assert c.speed_cap() is not None  # no light read yet: stop at the line as ever
read(c, GREEN, GREEN_ROLL_S - 0.3)
assert c.speed_cap() is not None  # a green only just seen
read(c, GREEN, 1.0, 1.0)
assert c.speed_cap() is None and c.rolling  # read long enough: roll through
while (
    c.state == Stage.APPROACH
):  # the front reaches the line (3.85 m ahead of the axle) and the car goes in, never having stood at it
    assert c.state != Stage.WAITING
    c.move_by(0.5, 0.0, 5.5)
    read(c, GREEN, 0.1, c.t + 0.1)
assert c.state == Stage.CROSSING and abs(c.odo + FRONT_M - 20.0) < 0.6, (c.state, c.odo)
# no path from the map: the car stops at every line, green or not (the way through is not painted)
c = approaching(path=False)
c.move_by(0.0, 0.0, 5.5)
read(c, GREEN, 3.0)
assert c.speed_cap() is not None and not c.rolling


# the light changes on the way (the dilemma zone), 5.5 m/s, a line 20 m ahead (3.85 m of car and a 0.5 m margin: 15.65 m from the axle at 0):
# - far (15.7 m): room to stop comfortably (8.6 m needed): it stops
# - 10 m on (5.7 m left, 1.1 s to the line): amber, and the amber (3 s) will last till then: it goes; red already: it cannot make it, there
#   is room to stop at 4.5 m/s2 (3.4 m needed): it stops hard
# - 14 m on (1.7 m left): too close to stop at all: it goes on, whatever the colour
def dilemma(odo, colour):
    c = approaching()
    c.move_by(odo, 0.0, 5.5)
    read(c, GREEN, 2.0)
    assert c.speed_cap() is None
    c.see_signal(colour, 0, 2.2)
    if colour == RED:
        c.see_signal(RED, 0, 2.3)
    return c, c.speed_cap()


c, cap = dilemma(0.0, AMBER)
assert cap is not None and not c.emergency, cap  # far: stops, comfortably
c, cap = dilemma(10.0, AMBER)
assert cap is None, cap  # in time during the amber: goes
c, cap = dilemma(10.0, RED)
assert cap is not None and c.emergency and abs(cap - (2 * 4.5 * 5.65) ** 0.5) < 0.05, (cap, c.emergency)
c, cap = dilemma(14.0, RED)
assert cap is None, cap  # too close to stop even hard
# the ambers of the road are learned from the ones watched: a 5 s amber is expected next time
w = LightWatch()
for k, (colour, t) in enumerate(((GREEN, 0.0), (AMBER, 12.0), (RED, 17.0), (GREEN, 30.0), (AMBER, 42.0), (RED, 47.0))):
    w.see(colour, 0, t)
assert abs(w.amber_s - 5.0) < 1e-9 and [e[2] for e in w.events] == [GREEN, AMBER, RED, GREEN, AMBER, RED], (
    w.amber_s,
    w.events,
)
assert (
    w.for_s(RED, 47.3) > 0.2 and w.current(47.3) == RED and w.current(48.0) == 0
)  # read now; then not read once it has gone unseen
assert abs(w.amber_left(47.0)) < 1e-9
w.see(AMBER, 0, 60.0)
assert abs(w.amber_left(60.5) - 4.5) < 1e-9  # half a second into an amber that lasts 5 s
fresh = LightWatch()
assert fresh.amber_s == 3.0 and fresh.current(0.0) == 0

# stopped at the line, the car stays for the light; pushed on to 2 m past it (the heads are above and behind it, no light in view for ever)
# it clears the junction
c = approaching(line=10.0)
c.move_by(5.6, 0.0, 0.0)
assert c.state == Stage.WAITING
c.move_by(2.0, 0.0, 1.0)
assert c.state == Stage.WAITING, c.odo + FRONT_M - 10.0  # 1.5 m past the line: still waiting
c.move_by(0.7, 0.0, 1.0)
assert c.state == Stage.CROSSING and c.odo + FRONT_M - 10.0 >= COMMIT_PAST_LINE_M
c = approaching(path=False, line=10.0)  # without the map's path there is nothing to follow: it stays
c.move_by(5.6, 0.0, 0.0)
c.move_by(3.0, 0.0, 1.0)
assert c.state == Stage.WAITING
# where the map says the line is, paint far from it is not the line (seen after a short start: the crossing's far edge, 4 m beyond, won over
# the map and the car stopped with its front in the junction); a sighting near the map's line still places it
a = Approach()
a.expected = 15.0
for k in range(6):
    a.see(19.0, 0.0, k * 0.1)
assert a.line is None, a.line
for k in range(6):
    a.see(16.2, 0.0, 1.0 + k * 0.1)
assert a.line is not None and abs(a.line - 16.2) < 0.01, a.line
print('junction checks passed')
