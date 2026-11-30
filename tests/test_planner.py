"""Checks for the pure planner and safety logic: python3 tests/test_planner.py"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from planner_logic import BUMPER_M, Obj, Planner, SafetyGate  # noqa: E402

CAM = dict(fx=284.1, fy=284.1, cx=320.0, img_h=352)
CRUISE = 20 / 3.6


def at(cls, z, x_m=0.0, w_m=0.6, h_px=None, y=None):
    """An object whose box centre is x_m right of the camera axis at planar depth z (metres)."""
    zz = z if math.isfinite(z) else 10.0
    w = w_m * CAM['fx'] / zz
    h = h_px if h_px is not None else 1.7 * CAM['fy'] / zz
    u = CAM['cx'] + x_m * CAM['fx'] / zz
    return Obj(cls, (u - w / 2, 150.0 if y is None else y, w, h), z)


def new(cruise=CRUISE):
    p = Planner(cruise_mps=cruise, **CAM)
    return p


def run(p, objs, t, stamp=None):
    p.see(objs, t if stamp is None else stamp)
    return p.decide(t)


# nothing seen yet -> brake; empty road -> cruise
assert new().decide(0.0).speed == 0.0
d = run(new(), [], 1.0)
assert d.speed == CRUISE and d.reason == 'cruise', d

# perception older than 0.3 s -> brake
p = new(); run(p, [], 1.0)
assert p.decide(1.29).speed == CRUISE and p.decide(1.31).speed == 0.0 and p.decide(1.31).reason == 'no perception'

# two limits: no NEW result for 0.3 s (the design rule), and the image behind the current result older than 0.5 s.
# a result may arrive late (image 0.25 s old on arrival) and must not trip the silence rule:
p = new(); p.see([], 1.0, arrived=1.25)
assert p.decide(1.45).speed == CRUISE, 'image 0.45 s old, result 0.20 s old'
assert p.decide(1.51).reason == 'no perception', 'image older than 0.5 s'
p = new(); p.see([], 1.0, arrived=1.05)
assert p.decide(1.34).speed == CRUISE and p.decide(1.36).reason == 'no perception', 'silent for 0.3 s'

# pedestrian in the lane, close -> emergency brake; same distance but in the next lane (5.5 m) -> cruise
assert run(new(), [at('person', 8.0)], 1.0).reason == 'brake'
assert run(new(), [at('person', 8.0, x_m=5.5)], 1.0).speed == CRUISE
assert run(new(), [at('person', 8.0, x_m=-5.5, w_m=2.0)], 1.0).speed == CRUISE
# a wide car whose edge reaches into the corridor counts
assert run(new(), [at('car', 8.0, x_m=2.0, w_m=1.8)], 1.0).reason == 'brake'
# classes that are not road users are ignored
assert run(new(), [at('umbrella', 3.0)], 1.0).speed == CRUISE

# distance is measured from the FRONT BUMPER, not the camera
assert BUMPER_M == 2.13
d = run(new(), [at('car', 12.0)], 1.0)
assert abs(d.gap - (12.0 - BUMPER_M)) < 1e-9, d

# the stopping threshold at 20 km/h is 10.2 m of bumper gap: v*0.5 + v^2/(2*3.5) + 3 (model measured: 4.0 m/s^2)
assert run(new(), [at('person', 10.1 + BUMPER_M)], 1.0).reason == 'brake'
d = run(new(), [at('person', 10.4 + BUMPER_M)], 1.0)
assert d.reason == 'follow' and 0 < d.speed < CRUISE, d
# SLOW aims for the speed from which gentle braking stands 3.5 m short; the command gets there at <= 2.0 m/s^2
assert abs(Planner.stop_speed(11.0) - 2.0 * (-0.8 + (0.64 + 7.5) ** 0.5)) < 1e-9
assert abs(run(new(), [at('car', 11.0 + BUMPER_M)], 1.0).speed - (CRUISE - 2.0 / 15)) < 1e-9       # one tick of the ramp
assert run(new(), [at('car', 30.0)], 1.0).reason == 'cruise'
# the nearest object in the path wins
assert abs(run(new(), [at('car', 30.0), at('person', 6.0)], 1.0).gap - (6.0 - BUMPER_M)) < 1e-9

# latched brake: after stopping, one missed frame does not release; 1.0 s of clear road does
p = new(); run(p, [at('person', 7.0)], 1.0)
assert run(p, [], 1.1).speed == 0.0          # (the person is carried for a moment, then the 1 s wait runs)
assert run(p, [], 1.9).speed == 0.0          # first clear decision: the 1.0 s of room starts here
assert run(p, [], 2.8).speed == 0.0
assert 0 < run(p, [], 2.95).speed <= 0.2 * 2.5 + 1e-9      # then it sets off on a ramp, not at once to cruise
# while braked (commanded speed 0) a person at 8 m gap must NOT release the brake
p = new(); run(p, [at('person', 6.0)], 1.0)
assert run(p, [at('person', 8.0 + BUMPER_M)], 1.2).speed == 0.0

# own bonnet (the measured sim case) is ignored; a real near car overlapping the bonnet is kept
assert run(new(), [Obj('car', (89, 284, 478, 64), 1.67)], 1.0).speed == CRUISE
assert run(new(), [Obj('car', (240, 193, 259, 154), 2.88)], 1.0).reason == 'brake'

# no distance, step 1: had a distance < 0.3 s ago -> predict from it and own speed
p = new(); first = at('person', 30.0); run(p, [first], 1.0)
d = run(p, [Obj('person', first.box, float('nan'))], 1.2)
assert abs(d.gap - (30.0 - CRUISE * 0.2 - BUMPER_M)) < 1e-6 and d.reason == 'cruise', d
# step 2: never had one -> box height with the SMALLEST plausible height (person 1.0 m): 28 px -> 10.15 m
d = run(new(), [at('person', float('nan'), h_px=28.41)], 1.0)
assert abs(d.gap - (10.0 - BUMPER_M)) < 0.01 and d.reason == 'brake', d
# step 3: box cut off by the image bottom, height useless -> brake
d = run(new(), [Obj('person', (300, 200, 40, 152), float('nan'))], 1.0)
assert d.reason == 'brake' and d.gap == 0.0, d
# a no-distance object clearly outside the lane does not brake
assert run(new(), [at('car', float('nan'), x_m=8.0, h_px=20)], 1.0).speed == CRUISE

# the car keeps moving while an image is processed: the gap shrinks by speed x image age
p = new(); p.see([at('car', 14.0)], 1.0, arrived=1.3)
d = p.decide(1.4)
assert abs(d.gap - (14.0 - BUMPER_M - CRUISE * 0.4)) < 1e-9 and d.reason == 'brake', d
# ...but a car standing still does not move: no correction once the commanded speed is 0
d = p.decide(1.45)
assert abs(d.gap - (14.0 - BUMPER_M)) < 1e-9, d


# whole camera view: people are tracked wherever they are, and braked for when on course to enter the lane
def walk(x0, vx, z=16.0, n=8, dt=0.1, cls='person', zs=None):
    """n results dt apart: an object moving sideways at vx m/s from x0 while the car closes in at cruise speed from z."""
    p, out = new(), []
    for i in range(n):
        t = 1.0 + i * dt
        true_z = z - CRUISE * i * dt
        o = at(cls, true_z, x_m=x0 + vx * i * dt)                              # where it really appears in the image
        out.append(run(p, [Obj(o.cls, o.box, true_z * (zs[i % len(zs)] if zs else 1.0))], t))   # distance may jitter
    return out


def braked(ds):
    return any(d.reason in ('brake', 'follow') for d in ds)


# walking towards the lane from 3.5 m out: react while still OUTSIDE the corridor (edge at 1.4 m + half a person)
ds = walk(-3.5, 1.0)
assert braked(ds) and abs(-3.5 + 1.0 * 0.7) > 1.7, ds[-1]
assert braked(walk(3.5, -1.0)), 'from the other side too'
# standing beside the road, or walking away, or drifting slower than walking pace -> keep driving
assert not braked(walk(-3.5, 0.0)) and not braked(walk(-2.4, -1.0)) and not braked(walk(-3.0, 0.2))
# one or two sightings are not a motion estimate yet
assert not braked(walk(-3.5, 1.0, n=3))
# standing person whose DISTANCE reading jitters by 9 % (measured error) must not look like walking
assert not braked(walk(4.0, 0.0, n=16, zs=[1.09, 0.91, 1.0, 0.95, 1.05]))
# far out in the view: only matters if they can get there before the car does
assert not braked(walk(-9.0, 1.5)), 'a walker 9 m out cannot reach the lane in time'
assert braked(walk(-9.0, 4.0)), 'a runner/cyclist from 9 m out can'
# vehicles are not predicted sideways (yet): only their presence in the lane counts
assert not braked(walk(-5.5, 1.5, cls='car'))

# the commanded speed is NOT the car's speed (restarting, braking). Seen live: car standing, command 20 km/h, a person
# standing 4.7 m beside the lane looked like they were walking in -> 11 false brakes. With the speedometer: no brake.
def drive(speed_at, x0=4.7, vx=0.0, z=12.0, n=16, dt=0.1):
    """The car really moves at speed_at(t) while commanded to cruise; the speedometer reports it."""
    p, out, gone = new(), [], 0.0
    for i in range(n):
        t = 1.0 + i * dt
        v = speed_at(i * dt)
        gone += speed_at((i - 0.5) * dt) * dt if i else 0.0
        p.odometry(t, v)
        o = at('person', z - gone, x_m=x0 + vx * i * dt)
        p.see([o], t)
        out.append(p.decide(t))
        p.speed = CRUISE                       # the case: still commanding cruise whatever the car does
    return out


assert not braked(drive(lambda t: 0.0)), 'standing car, standing person'
assert not braked(drive(lambda t: min(3.5 * max(t, 0), CRUISE), z=16.0)), 'car pulling away'
assert braked(drive(lambda t: 0.0, x0=3.5, vx=-1.0, z=9.0)), 'a walker is still caught with the car standing'
# travel since the image also comes from the speedometer: a standing car has not closed any distance
p = new(); p.odometry(1.0, 0.0); p.see([at('car', 14.0)], 1.0, arrived=1.3); p.odometry(1.4, 0.0)
assert abs(p.decide(1.4).gap - (14.0 - BUMPER_M)) < 1e-9
# a speedometer that goes silent -> brake
p = new(); p.odometry(1.0, 3.0); p.see([], 1.5)
assert p.decide(1.5).reason == 'no speed' and p.decide(1.5).speed == 0.0

# ---- closed loop: a simulated car that obeys the planner (3.5 m/s^2), a person who crosses and STAYS in the camera view
def crossing(person_x, z0=20.0, speedometer=True, seconds=14.0, dt=0.1):
    """person_x(t) = metres right of the lane centre, at z0 m ahead of the start. Returns [(t, car_pos, car_v, x, decision)]."""
    p, pos, v, log = new(), 0.0, CRUISE, []
    for i in range(int(seconds / dt)):
        t = 1.0 + i * dt
        if speedometer:
            p.odometry(t, v)
        z, x, objs = z0 - pos, person_x(i * dt), []
        if z > 1.0 and 0 < CAM['cx'] + x * CAM['fx'] / z < 640:      # inside the camera's field of view
            objs = [at('person', z, x_m=x)]
        p.see(objs, t)
        d = p.decide(t)
        v_new = max(v - 3.5 * dt, d.speed) if d.speed < v else min(v + 3.5 * dt, d.speed)
        pos, v = pos + (v + v_new) / 2 * dt, v_new
        log.append((i * dt, pos, v, x, d))
    return log


def check_drives_on(log, z0=20.0):
    in_lane = [r for r in log if abs(r[3]) < 1.7]
    t_left = max(r[0] for r in in_lane)
    assert min(z0 - r[1] - BUMPER_M for r in in_lane if r[2] > 0.1 or z0 - r[1] > BUMPER_M) >= 2.0, 'kept 2 m while the person was in the lane'
    late = [r for r in log if r[0] > t_left + 1.3 and r[1] < z0]       # 1.0 s hold + margin
    slowed = [(round(r[0], 1), r[4].reason) for r in late if r[4].reason != 'cruise']    # not even slowed: no stop, no crawl
    assert not slowed, ('braked or slowed again after the person had left the lane', slowed[:6])
    assert log[-1][1] > z0 + 3.0, ('did not drive on past the person', log[-1][1])


stays = lambda t: min(-3.8 + 1.0 * t, 4.7)      # walks across, then STANDS 4.7 m beside the lane, still in view
check_drives_on(crossing(stays))
# after crossing, a step back towards the lane and out again (0.6 m, while still well ahead of the car) is not a return
sway = lambda t: stays(t) - (0.6 * math.sin((t - 9.0) * math.pi) if 9.0 < t < 10.0 else 0.0)      # while standing
log = crossing(sway, z0=65.0)
assert 65.0 - log[99][1] > 8.0, 'test setup: the car must still be short of the person during the step'
check_drives_on(log, z0=65.0)

# but someone who really turns back is braked for again, before they reach the lane
# (turns round at 3.4 m out, t = 7.2 s, just as the car has restarted and the person is still well ahead of it)
turns = lambda t: stays(t) if t < 7.2 else max(3.4 - 1.2 * (t - 7.2), 0.0)       # ...and stops in the lane
log = crossing(turns, z0=55.0)
assert 55.0 - log[72][1] > 12.0, 'test setup: the car must still be short of the person when they turn'
again = [r for r in log if r[0] > 7.2 and r[4].reason in ('brake', 'follow') and r[3] > 1.7]
assert again, 'turned back: no reaction while still outside the lane'
assert min(55.0 - r[1] - BUMPER_M for r in log) >= 2.0 and log[-1][2] < 0.1, 'turned back: must stop 2 m short and wait'

# ---- distance readings are noisy far out (1-2 px of disparity): one reading must not decide
def feed(readings, v=0.0, boxes=None, dt=0.1, p=None, t0=1.0):
    """One result per reading for the same object dead ahead, car speed v (speedometer). Returns the decisions."""
    p = p or new()
    out = []
    for i, z in enumerate(readings):
        t = t0 + i * dt
        p.odometry(t, v)
        box = boxes[i] if boxes else (300, 180, 40, 30)
        p.see([Obj('car', box, z)], t)
        out.append(p.decide(t))
    return p, out


# one low spike on an object tracked at 17 m does not brake...
_, ds = feed([17.0] * 6 + [11.0] + [17.0] * 3)
assert all(d.reason != 'brake' for d in ds), [d.reason for d in ds]
# ...but a first sighting that is close brakes at once, and so does a very near reading on a known object
assert feed([8.0], v=CRUISE)[1][0].reason == 'brake'
assert feed([17.0] * 6 + [6.0], v=CRUISE)[1][-1].reason == 'brake'
# for a VEHICLE a standing car needs little room: it may creep up (to the 3 m minimum), it may not jump to speed
d = feed([8.0])[1][-1]
assert d.reason == 'follow' and 0 < d.speed <= (d.gap - 3.0) / 2.0 + 1e-9, d
assert feed([5.4])[1][-1].speed == 0.0, 'inside 3.5 m: stand still'
# when readings disagree, the nearer ones count (car moving, so only this rule is at work): near/far mixed, 3 near of 8
mix = [0.0, 7.0, 7.0, 0.0, 7.0, 0.0, 7.0, 7.0]                  # metres read too far
_, ds = feed([20.0 - CRUISE * 0.1 * i + e for i, e in enumerate(mix)], v=CRUISE)
assert abs(ds[-1].gap - (20.0 - CRUISE * 0.7 - BUMPER_M)) < 0.05, ds[-1]
# car and object both still: readings jumping farther for 3 s must not release the brake (seen live: 12.8 m read 19.5 m)
p, ds = feed([12.0] * 8)
_, ds = feed([19.5] * 30, p=p, t0=1.8)
assert all(d.gap <= 12.0 - BUMPER_M + 1e-9 for d in ds), ('believed the far readings', next(d for d in ds if d.gap > 12.0 - BUMPER_M))
# ...but when the object in the image really changes (drives away: smaller, higher) the new distance is believed
p, _ = feed([12.0] * 8)
_, ds = feed([13.0 + i for i in range(20)], p=p, t0=1.8, boxes=[(300 + i, 180 - i, int(40 * 12 / (13 + i)), int(30 * 12 / (13 + i))) for i in range(20)])
assert ds[-1].speed > 0, ds[-1]
# and a moving car follows the filtered readings (no hold)
_, ds = feed([30.0 - 0.5556 * i for i in range(12)], v=CRUISE)
assert abs(ds[-1].gap - (30.0 - 0.5556 * 11 - BUMPER_M)) < 1.3, ds[-1]

# the real readings from the drive where it went wrong, replayed (the car's motion as recorded)
rec = json.load(open(os.path.join(os.path.dirname(__file__), 'data', 'parked_car_run105934.json')))
speed = rec['speed']
v_at = lambda t: next((v for s, v in reversed(speed) if s <= t), speed[0][1])
p, tick, released, false_early = new(), speed[0][0], [], []
for r in rec['results']:
    while tick <= r['arrived']:
        p.odometry(tick, v_at(tick)); tick += 0.02
    p.see([Obj(r['cls'], tuple(r['box']), r['z'] if r['z'] else float('nan'))], r['stamp'], arrived=r['arrived'])
    d = p.decide(r['arrived'])
    if r['true_z'] > 16.0 and d.reason == 'brake':
        false_early.append((r['stamp'], r['z'], r['true_z']))
    true_gap = r['true_z'] - BUMPER_M
    # once the car had stopped, whatever it commands must be safe for the TRUE room, not for the far readings
    safe = 3.5 * (-0.5 + math.sqrt(0.25 + 2 * max(true_gap - 3.0, 0) / 3.5))
    if r['stamp'] >= 14.0 and (d.speed > safe + 0.2 or d.gap > true_gap + 1.5):
        released.append((r['stamp'], r['z'], r['true_z'], d.reason, round(d.speed, 2), round(d.gap, 2)))
assert not released, ('believed the far readings after stopping', released[:4])
assert not false_early, ('braked on a low spike while the car was truly >16 m away', false_early)

# ---- objects that MOVE: the filter must not assume they stand still (seen live: two false brakes, gap read 0.0 and 1.5 m)
def moving(z0, closing, x_m=0.0, n=14, dt=0.1, errors=None):
    """A car ahead whose gap closes at `closing` m/s while we drive at cruise (0 = it drives as fast as we do)."""
    p, out = new(), []
    for i in range(n):
        t = 1.0 + i * dt
        p.odometry(t, CRUISE)
        z = z0 - closing * i * dt
        o = at('car', z, x_m=x_m, w_m=1.8, h_px=1.5 * CAM['fy'] / z)
        p.see([Obj('car', o.box, z + (errors[i % len(errors)] if errors else 0.0))], t)
        out.append((z, p.decide(t)))
    return p, out


for closing in (0.0, CRUISE / 2, CRUISE):                         # lead car as fast as us, half as fast, parked
    p, out = moving(22.0, closing)
    z, d = out[-1]
    assert abs(d.gap - (z - BUMPER_M)) < 0.35, (closing, z, d)
p, out = moving(22.0, -3.0)                                        # pulling away: lagging on the near side is acceptable
assert out[-1][1].gap <= out[-1][0] - BUMPER_M + 0.35 and out[-1][1].gap > out[-1][0] - BUMPER_M - 3.5, out[-1]
# the live case: a car in the NEXT lane, 7 m ahead, driving with us - never in our lane, never a brake
p, out = moving(7.0, -1.0, x_m=5.3)
assert all(d.reason == 'cruise' for _, d in out), [(round(z, 1), d.reason, round(d.gap, 1)) for z, d in out if d.reason != 'cruise'][:4]
# and one low spike on a car that drives with us must not brake either
_, out = moving(17.0, 0.0, errors=[0, 0, 0, 0, 0, 0, -6, 0, 0, 0, 0, 0, 0, 0])
assert all(d.reason != 'brake' for _, d in out), [d.reason for _, d in out]

# a detection that drops out for a moment does not release anything: vehicles and people are kept for 0.5 s
p = new(); [run(p, [at('car', 13.0)], 1.0 + 0.1 * i) for i in range(6)]
assert run(p, [], 1.6).gap < 13.0 and run(p, [], 1.9).gap < 13.0, 'one or two missed frames'
assert run(p, [], 2.2).gap == float('inf'), 'but not for ever'      # gone (SLOW itself lasts 1.0 s longer)
# after a hard brake for a vehicle that then disappears, wait 1 s before driving off
p = new(); run(p, [at('car', 8.0)], 1.0)
assert run(p, [], 1.7).speed == 0.0 and run(p, [], 2.6).speed == 0.0
assert 0 < run(p, [], 2.75).speed <= 0.2 * 2.5 + 1e-9

# a person cannot be farther than their box height allows (2.0 m tall at most): caps stereo readings that jump long
d = run(new(), [Obj('person', at('person', 12.0).box, 17.4)], 1.0)        # 1.7 m person at 12 m, read 45 % long
assert abs(d.gap - (2.0 * CAM['fy'] / at('person', 12.0).box[3] - BUMPER_M)) < 1e-9 and d.gap < 12.0 * 2.0 / 1.7, d
d = run(new(), [at('person', 12.0)], 1.0)                                  # a good reading is not touched
assert abs(d.gap - (12.0 - BUMPER_M)) < 1e-9, d
assert abs(run(new(), [Obj('car', at('car', 12.0).box, 17.4)], 1.0).gap - (17.4 - BUMPER_M)) < 1e-9, 'vehicles vary too much in height'

# an object that LOOKS the same size cannot have got much farther, however long the readings say so (moving car too)
boxed = lambda z: (300, 180, int(round(40 * 12 / z)), int(round(30 * 12 / z)))
_, ds = feed([12.0] * 8 + [19.5] * 25, v=1.0, boxes=[boxed(12.0)] * 33)
assert max(d.gap for d in ds[8:]) <= 12.0 * 1.15 - BUMPER_M + 1e-6, max(d.gap for d in ds)
# a lead car that really pulls away shrinks in the image, and the distance is followed
zs = [12.0 + 0.4 * i for i in range(30)]
_, ds = feed(zs, v=CRUISE, boxes=[boxed(z) for z in zs])
assert ds[-1].gap > zs[-1] - BUMPER_M - 3.5 and ds[-1].reason in ('cruise', 'follow'), ds[-1]

# stopped for a person: a reading just past the threshold must not creep the car forward; leaving the lane releases
p = new(); p.odometry(1.0, 0.0); run(p, [at('person', 9.5 + BUMPER_M)], 1.0)
for i, g in enumerate((10.6, 10.9, 11.5, 12.0, 11.0, 10.8, 11.6, 12.2, 12.0, 11.8, 12.1, 11.9, 12.0)):
    t = 1.1 + 0.1 * i; p.odometry(t, 0.0)
    assert run(p, [at('person', g + BUMPER_M)], t).speed == 0.0, ('crept towards a waiting person', g)
p = new(); run(p, [at('person', 9.0 + BUMPER_M)], 1.0)
p2 = [run(p, [at('person', 16.0 + BUMPER_M)], 1.1 + 0.1 * i) for i in range(20)]      # walked well away along the lane
assert p2[-1].speed > 0, p2[-1]

# safety gate: clamps, stale planner, latched e-stop until an explicit reset
g = SafetyGate()
assert g.gate(1.0) == (0.0, 0.0)
g.command(99.0, 2.0, 1.0)
assert g.gate(1.1) == (30 / 3.6, 0.5)
g.command(-3.0, -2.0, 1.2)
assert g.gate(1.2) == (0.0, -0.5)
g.command(5.0, 0.0, 2.0)
assert g.gate(2.31)[0] == 0.0, 'planner silent for 0.3 s'
g.estop(); g.command(5.0, 0.0, 3.0)
assert g.gate(3.0)[0] == 0.0
g.command(5.0, 0.0, 4.0)
assert g.gate(4.0)[0] == 0.0, 'stays latched'
g.reset()
assert g.gate(4.0)[0] == 5.0
g.command(float('nan'), float('nan'), 5.0)
assert g.gate(5.0) == (0.0, 0.0)

# the detector can report one vehicle as a car AND a truck: that is one object (one track), with the nearer distance
p = new()
p.see([Obj('car', (305, 180, 31, 24), 20.0), Obj('truck', (306, 180, 29, 23), 17.0)], 1.0)
assert (len(p.tracks), len(p.seen), p.seen[0][2]) == (1, 1, 17.0), (len(p.tracks), p.seen)
# two different vehicles that only partly overlap stay two; a person in front of a car stays a person and a car
p = new()
p.see([Obj('car', (290, 180, 40, 30), 20.0), Obj('car', (315, 182, 40, 30), 18.0)], 1.0)
assert len(p.tracks) == 2, p.tracks
p = new()
p.see([Obj('car', (300, 170, 40, 60), 12.0), Obj('person', (301, 171, 39, 59), 11.0)], 1.0)
assert len(p.tracks) == 2, p.tracks

# road contact (vehicles, camera height given): a box bottom on a flat road gives a second distance; the NEARER one counts
def road(cls, z_stereo, bottom, h=1.7, height=30):
    p = Planner(284.1, 284.1, 320.0, 352, 20 / 3.6, cam_height_m=h)
    p.see([Obj(cls, (305, bottom - height, 31, height), z_stereo)], 1.0)
    return p.seen[0][2]
foot = lambda z: round(176 + 1.7 * 284.1 / z)                  # image row where a thing z m away meets the road
assert abs(road('car', 18.0, foot(14.0)) - 1.7 * 284.1 / (foot(14.0) - 176)) < 1e-9     # stereo long: road wins
assert road('car', 12.0, foot(14.0)) == 12.0                   # stereo nearer: stereo stays
assert road('car', 18.0, foot(14.0), h=0.0) == 18.0            # no camera height (default, uncalibrated camera): off
assert Planner(284.1, 284.1, 320.0, 352, 5.0).cam_height == 0.0
assert road('car', 12.0, 290, height=60) == 12.0               # bottom hidden by the own bonnet
assert road('car', 12.0, 351, height=60) == 12.0               # box cut off by the image edge
assert road('car', 18.0, 178, height=14) == 18.0               # at the horizon: no road distance
assert road('car', 30.0, 240) == 30.0                          # road says under half of stereo: not believed
assert road('person', 18.0, foot(14.0), height=30) == 18.0     # vehicles only (30 px: under the 2 m person-height cap)

print('planner and safety checks passed')
