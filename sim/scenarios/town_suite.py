#!/usr/bin/env python3
"""The car's behaviours, one scenario each, driven on the laptop in Parallax Town and scored from the simulator's truth (gt.jsonl) and the
planner's log (planner.jsonl):

  lane_hold    straight on a road: stays in its lane
  signal       a signalled junction straight on: stops at the line, enters only on green, keeps its lane through and after
  right_turn   a right turn: ends in the right lane of the road it turns into
  left_turn    a left turn from the left lane, on the arrow
  emergency    an emergency stop while driving: stopped within 3 s, held, drives on after the reset
  lane_loss    the camera sees no lane for 6 s: the car holds its lane from the map and odometry, slowly, and goes on
  obstacle     a person-sized obstacle appears 14 m ahead at 4 m/s: the car stops before it
  follow       a slow lead car (3 m/s): the car keeps a gap, never touches it, stops behind it at the light
  route        the map route of four junctions (straight, three right turns) to its destination, stopping there
  route_lefts  from the left lane: straight, then three left turns on the arrows (a counter-clockwise block), to its destination
  route_mixed  straight, straight, right turn onto another road: the destination three junctions on
  route_rights straight, right, right: the way back west
  jam          a road ahead is blocked and the traffic service says so: the car goes round and arrives
  new_destination  a new destination sent while driving: the car takes it up and arrives there
  zebra        a person steps onto the crossing beyond a junction in the car's lane: it stops short, waits, goes on
  taxi_click   the same four rides, asked for as a passenger clicks them on the dashboard's map (the ride queue)
  taxi         four rides in a row: each destination reached and stood at, the passenger gets out, the next ride is sent

    python3 scenarios/town_suite.py [name ...]        (all when none is named)    ->  data/suite/<time>/report.txt

Checks common to all: no collision while moving; the car moved; never on the wrong side of a road (nearest lane of the map that points the
same way is within WRONG_SIDE_M). Needs the town built (python3 make_town.py) and the laptop stack (see drive_test.sh)."""

import json
import math
import os
import pathlib
import re
import shutil
import signal
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
sys.path.insert(0, str(SIM))
sys.path.insert(0, str(SIM / 'controllers' / 'hil_signals'))
import make_town as T  # noqa: E402
import signal_plan  # noqa: E402
from signal_plan import state  # noqa: E402

OBSTACLE_AHEAD_M = 14.0
LEAD_ONLY = (  # one slow car 20 m ahead of ours on its road, nobody else
    '<routes>\n  <vType id="slow" maxSpeed="3" accel="1.5" decel="4.5" lcStrategy="0" lcSpeedGain="0" lcKeepRight="0" lcCooperative="0"/>\n'
    '  <route id="row1_east" edges="END_J01_W_J01 J01_J11 J11_J21 J21_END_J21_E"/>\n'
    '  <vehicle id="lead" type="slow" route="row1_east" depart="0.5" departLane="0" departPos="30" departSpeed="3"/>\n</routes>\n'
)
PASSER = (  # a car in the left lane that comes up from behind at 9 m/s while ours starts: the lane is not free until it has passed
    '<routes>\n  <vType id="fast" maxSpeed="9" accel="3" decel="4.5" lcStrategy="0" lcSpeedGain="0" lcKeepRight="0" lcCooperative="0" jmDriveAfterRedTime="1000"/>\n'
    '  <route id="row1_east" edges="END_J01_W_J01 J01_J02"/>\n'
    '  <vehicle id="passer" type="fast" route="row1_east" depart="0.5" departLane="1" departPos="0" departSpeed="9"/>\n</routes>\n'
)
MAP = json.load(open(SIM.parent / 'config' / 'maps' / 'town_map.json'))
FRONT_M = 3.85
STRADDLE_M = 2.0  # a lane is 5.4 m wide, the car 2 m: this far from the centre of the nearest lane the car's side is over its line
WRONG_SIDE_M = (
    2.7  # further than this from the nearest lane going the same way: on the wrong side (a lane is 5.4 m wide)
)
LANE_OK_M = 0.8  # keeping the lane
GRACE_AMBER_S = 2.0  # entering this long after the amber came on is a car that could not stop (the dilemma)
# the following-gap test (T6): the same lead at 4.5 m/s, driving through the signals so that the road is long enough to settle
LEAD_THROUGH = LEAD_ONLY.replace('maxSpeed="3"', 'maxSpeed="4.5" jmDriveAfterRedTime="1000"').replace(
    'departSpeed="3"', 'departSpeed="4.5"'
)

# TARGET=board LINK=eth in the environment: the car runs on the RDK X5 instead of the laptop stand-in
ENV = dict(
    TARGET=os.environ.get('TARGET', 'laptop'),
    LINK=os.environ.get('LINK', 'usb'),
    IMPL='cpp',
    STEER='true',
    STOP_LINE='true',
    SCENARIO='empty',
    HIL_END_ARRIVED_S='4',  # the drive is over this long after the last arrival (each scenario's end_s is the fallback)
    DISPLAY=os.environ.get('DISPLAY', ':0'),
    STANDIN_PYTHON=os.path.expanduser('~/rdk_x5/venv/bin/python'),
    DASH='1',
    DASH_CPP='1',
)
J = T.node_id


# ---- geometry from the map ---------------------------------------------------------------------------------------------------------------
def lanes_pointing(yaw):
    """The map's road lanes (not the junctions) that run the way the car points: [(points, id)]."""
    out = []
    for lane in MAP['lanes']:
        p = lane['shape']
        heading = math.atan2(p[-1][1] - p[0][1], p[-1][0] - p[0][0])
        if abs(math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))) < math.radians(35):
            out.append((p, lane['id']))
    return out


def nearest_lane(x, y, yaw):
    """-> (distance, lane id) of the nearest same-direction lane's centre line (straight lanes: the town's lanes are), or None in a junction."""
    best = None
    for p, lane_id in lanes_pointing(yaw):
        (x0, y0), (x1, y1) = p[0], p[-1]
        length = math.hypot(x1 - x0, y1 - y0)
        along = ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / length
        if not -1.0 <= along <= length + 1.0:
            continue
        d = abs((x - x0) * (y1 - y0) - (y - y0) * (x1 - x0)) / length
        if best is None or d < best[0]:
            best = (d, lane_id)
    return best


def lane_error(x, y, yaw):
    found = nearest_lane(x, y, yaw)
    return None if found is None else found[0]


def lane_pose(lane_id, offset):
    """(x, y, yaw) of a map lane `offset` metres from its start."""
    lane = next(l for l in MAP['lanes'] if l['id'] == lane_id)
    (x0, y0), (x1, y1) = lane['shape'][0], lane['shape'][-1]
    yaw = math.atan2(y1 - y0, x1 - x0)
    return x0 + offset * math.cos(yaw), y0 + offset * math.sin(yaw), yaw


def road_point(road, offset):
    """[(x, y)] `offset` metres into each lane of a road."""
    return [lane_pose(l['id'], offset)[:2] for l in MAP['lanes'] if l['road'] == road]


def approach_lines():
    """[(junction, group, (x, y), unit travel direction)] of every approach's stop line."""
    out = []
    for (i, j), (cx, cy) in T.centres().items():
        for arm, (dx, dy) in T.ARMS.items():
            reach = T.HALF + T.ARM
            along_x = dx != 0
            out.append((J(i, j), 'A' if along_x else 'B', (cx + dx * reach, cy + dy * reach), (-dx, -dy)))
    return out


LINES = approach_lines()


def entries(gt):
    """[(t, junction, group)] each time the car's front passes a stop line in its direction of travel (within the road's width)."""
    found, seen = [], set()
    for g in gt:
        fx, fy = g['x'] + FRONT_M * math.cos(g['yaw']), g['y'] + FRONT_M * math.sin(g['yaw'])
        for junction, group, (lx, ly), (ux, uy) in LINES:
            side = (fx - lx) * ux + (fy - ly) * uy  # past the line along the arm's travel direction
            across = abs(-(fx - lx) * uy + (fy - ly) * ux)
            key = (junction, ux, uy)
            if (
                0.0 <= side < 1.5
                and across < T.HALF
                and key not in seen
                and g['v'] > 0.3
                and math.cos(g['yaw']) * ux + math.sin(g['yaw']) * uy > 0.7
            ):
                seen.add(key)
                found.append((g['t'], junction, group))
    return found


def legal(t, group):
    """Entering at t is legal: green (straight or the left arrow), or at most GRACE_AMBER_S into amber."""
    now = (state(t, group, 'straight'), state(t, group, 'left'))
    if 'green' in now:
        return True
    return any(
        state(t - dt, group, kind) == 'green' for dt in (0.5, 1.0, 1.5, GRACE_AMBER_S) for kind in ('straight', 'left')
    )


# ---- one drive ---------------------------------------------------------------------------------------------------------------------------
def drive(name, out, secs, end_s, rou=None, **env):
    log = out / f'{name}.log'
    if rou is not None:  # a scenario's own traffic: written for this drive, the town's default restored after it
        (SIM / 'worlds' / 'rdk_town_net' / 'sumo.rou.xml').write_text(rou)
    full = {
        **os.environ,
        **ENV,
        'END_S': str(end_s),
        'HEAD_DUMP': str(out / f'{name}_heads'),
        **{k: str(v) for k, v in env.items()},
    }
    started = time.time()
    with open(log, 'w') as f:
        subprocess.run(
            ['timeout', str(secs + 300), str(HERE / 'drive_test.sh'), str(secs), 'town'],
            stdout=f,
            stderr=subprocess.STDOUT,
            env=full,
            cwd=SIM,
        )
    if rou is not None:
        T.write_sumo_config()
    text = log.read_text(errors='replace')
    folder = next(
        (line.split('logs: ')[1].strip() for line in reversed(text.splitlines()) if line.startswith('logs: ')), None
    )
    if folder is None:
        return None, text[-600:], time.time() - started
    return SIM / folder, text, time.time() - started


def load(folder):
    gt = [json.loads(line) for line in open(folder / 'gt.jsonl') if line.strip()]
    plan = [json.loads(line) for line in open(folder / 'planner.jsonl') if line.strip()]
    return gt, plan


def switched_on(plan, env):
    """The car did the driving the scenario is about. (7 Dec: with the settings lost, the car coasted straight with lane following and
    junction handling off, and every behaviour check of a straight drive still passed.)"""
    lane = sum(1 for r in plan if r.get('lane'))
    checks = [('the car followed its lane', lane > len(plan) // 10, f'a lane in {lane} of {len(plan)} planner reports')]
    if env.get('STOP_LINE', ENV['STOP_LINE']) == 'true' and env.get('ROUTE_FROM', 'none') != 'none':
        junction = sum(1 for r in plan if r.get('junction'))
        mapped = sum(1 for r in plan if r.get('map'))
        checks += [
            (
                'the car handled junctions on its route',
                junction > len(plan) // 2 and mapped > 0,
                f'junction state in {junction}, map position in {mapped} of {len(plan)}',
            )
        ]
    return checks


CHANGING = False  # in the drive being scored the car changed lanes on purpose: any other drive must not stray from its lane


def common(gt, text):
    checks = []
    hits = [line.strip() for line in text.splitlines() if line.strip().startswith('collisions while moving:')]
    checks.append(
        ('no collision while moving', bool(hits) and hits[-1].endswith(' 0'), hits[-1] if hits else 'no score')
    )
    moved = max((g['v'] for g in gt), default=0.0)
    checks.append(('the car moved', moved > 2.0, f'top speed {moved:.1f} m/s'))
    worst = 0.0
    for g in gt:
        if g['v'] > 0.5:
            e = lane_error(g['x'], g['y'], g['yaw'])
            worst = max(worst, e if e is not None and e > WRONG_SIDE_M else 0.0)
    checks.append(
        ('never on the wrong side', worst == 0.0, f'worst {worst:.1f} m from the nearest same-direction lane')
    )
    straddle, run = 0.0, 0.0
    last_t = None
    for g in gt:
        e = lane_error(g['x'], g['y'], g['yaw']) if g['v'] > 1.0 else None
        run = run + (g['t'] - last_t) if (e is not None and e > STRADDLE_M and last_t is not None) else 0.0
        straddle = max(straddle, run)
        last_t = g['t']
    checks.append(
        (
            'never driving between two lanes (over %.1f m off a lane centre for 1 s)' % STRADDLE_M,
            straddle < (4.0 if CHANGING else 1.0),  # a lane change is an S across the two lanes: about 20 m
            f'longest {straddle:.1f} s',
        )
    )
    changes = lane_changes(gt)
    if not CHANGING:
        checks.append(
            ('no lane change on a road', not changes, ', '.join(f'{a}->{b}@{t:.0f}s' for t, a, b in changes) or 'none')
        )
    return checks


def lane_changes(gt):
    """[(time, from lane, to lane)]: on one road the car moved from one lane to the one beside it (not the first 12 m of a road: where a turn settles)."""
    out, last = [], None
    for g in gt:
        found = nearest_lane(g['x'], g['y'], g['yaw']) if g['v'] > 1.0 else None
        if found is None or found[0] > 1.2:
            last = None
            continue
        edge, lane_id = found[1].rsplit('_', 1)[0], found[1]
        if last is not None and last[0] == edge and last[1] != lane_id and g['t'] - last[2] < 2.0:
            out.append((g['t'], last[1], lane_id))
        last = (edge, lane_id, g['t'])
    return out


def lane_keeping(gt, t0=0.0, t1=1e9, skip_junction=True):
    errors = [lane_error(g['x'], g['y'], g['yaw']) for g in gt if t0 <= g['t'] <= t1 and g['v'] > 0.5]
    errors = [e for e in errors if e is not None]
    return max(errors, default=0.0)


# ---- the scenarios -----------------------------------------------------------------------------------------------------------------------
def check_lane_hold(gt, plan, text):
    worst = lane_keeping(gt)
    travelled = max(g['x'] for g in gt) - gt[0]['x']
    return [
        ('keeps its lane (max centre error)', worst < LANE_OK_M, f'{worst:.2f} m'),
        ('drove 28 m or more', travelled > 28, f'{travelled:.0f} m'),
    ]


def check_signal(gt, plan, text):
    checks = []
    line_x = -(T.SPACING) - T.HALF - T.ARM  # J01's west approach
    entry = next((e[0] for e in entries(gt) if e[1] == J(0, 1)), 1e9)
    first_stop = next(
        (g for g in gt if g['v'] < 0.1 and g['t'] > 3 and g['t'] < entry), None
    )  # (it may roll through a green: no stop then)
    if first_stop is not None:
        gap = line_x - (first_stop['x'] + FRONT_M)
        checks.append(('stopped 0.2-1.5 m before the line', 0.2 <= gap <= 1.5, f'{gap:.2f} m'))
    crossings = [e for e in entries(gt) if e[1] == J(0, 1)]
    checks.append(('entered the junction', bool(crossings), str([round(c[0], 1) for c in crossings])))
    for t, junction, group in crossings:
        checks.append(
            (
                f'entered {junction} on a legal light at {t:.1f} s',
                legal(t, group),
                f'A {state(t, "A", "straight")} / B {state(t, "B", "straight")}',
            )
        )
    end = [g for g in gt if g['x'] > -60]
    if end:
        e = lane_keeping(gt, end[0]['t'], end[-1]['t'])
        checks.append(('in its lane after the junction', e < 1.0, f'{e:.2f} m'))
    return checks


def check_right_turn(gt, plan, text):
    lanes_x = (
        -T.SPACING - 8.06,
        -T.SPACING - 2.69,
    )  # the south road from J01: either lane of the southbound carriageway
    rows = [g for g in gt if g['v'] > 0.5 and g['y'] < -25.0 and abs(g['yaw'] + math.pi / 2) < 0.35]
    err = max((min(abs(g['x'] - x) for x in lanes_x) for g in rows), default=99.0)
    return [
        (
            'ends in a lane of its own side of the road it turned into, in the middle of it',
            rows != [] and err < 1.5,
            f'{err:.2f} m from the nearest lane centre',
        ),
        (
            'no unlit entry',
            all(legal(t, g) for t, _, g in entries(gt)),
            'entries ' + str([round(e[0], 1) for e in entries(gt)]),
        ),
    ]


def check_left_turn(gt, plan, text):
    lanes_x = (
        -T.SPACING + 2.69,
        -T.SPACING + 8.06,
    )  # northbound road from J01: either lane of the northbound carriageway
    rows = [g for g in gt if g['v'] > 0.5 and g['y'] > 25.0 and abs(g['yaw'] - math.pi / 2) < 0.35]
    err = max((min(abs(g['x'] - x) for x in lanes_x) for g in rows), default=99.0)
    return [
        (
            'ends in a lane of its own side of the road it turned into, in the middle of it',
            rows != [] and err < 1.5,
            f'{err:.2f} m from the nearest lane centre',
        ),
        (
            'entered on a legal light',
            all(legal(t, g) for t, _, g in entries(gt)),
            'entries ' + str([round(e[0], 1) for e in entries(gt)]),
        ),
    ]


def check_lane_change(gt, plan, text):
    """From the right lane to a left turn: the car changes to the left lane on the road (an S across, so the lane seen is the right one,
    then the left one, with nothing between that is on a lane's centre for long), then turns left."""
    seen = []
    for g in gt:
        found = nearest_lane(g['x'], g['y'], g['yaw']) if g['v'] > 1.0 else None
        if found is not None and found[0] <= 1.0 and found[1].startswith('END_J01_W_J01'):
            if not seen or seen[-1][1] != found[1]:
                seen.append((g['t'], found[1]))
    turned = [g for g in gt if g['v'] > 0.5 and g['y'] > 25.0 and abs(g['yaw'] - math.pi / 2) < 0.35]
    return [
        (
            'on the road before the junction: the right lane, then the left lane, once',
            [x[1] for x in seen] == ['END_J01_W_J01_0', 'END_J01_W_J01_1'],
            ', '.join(f'{k}@{t:.0f}s' for t, k in seen) or 'none',
        ),
        ('then turned left onto the northbound road', turned != [], f'{len(turned)} samples'),
    ] + check_left_turn(gt, plan, text)


def check_emergency(gt, plan, text):
    on, reset = 3.0, 8.0
    after = [g for g in gt if on + 3.0 <= g['t'] <= reset]
    held = max((g['v'] for g in after), default=9.0)
    resumed = max((g['v'] for g in gt if g['t'] > reset + 2.0), default=0.0)
    stopped_at = next((g['t'] for g in gt if g['t'] >= on and g['v'] < 0.1), None)
    return [
        (
            'stopped within 3 s of the e-stop',
            stopped_at is not None and stopped_at - on <= 3.0,
            'stopped at %s' % (None if stopped_at is None else f'{stopped_at - on:.1f} s'),
        ),
        ('held still until the reset', held < 0.1, f'top speed while held {held:.2f} m/s'),
        ('drove on after the reset', resumed > 1.0, f'{resumed:.1f} m/s'),
    ]


def check_lane_loss(gt, plan, text):
    start, end = 3.5, 8.5  # inside the camera's blackout (3.0 to 9.0 s)
    inside = [g for g in gt if start <= g['t'] <= end]
    reasons = {r['reason'] for r in plan if start <= r['t'] <= end}
    worst = lane_keeping(gt, start, end)
    slowest = min((g['v'] for g in inside), default=0.0)
    fastest = max((g['v'] for g in inside if g['t'] >= 5.5), default=0.0)  # (after the slowdown from the cruise speed)
    return [
        ('keeps its lane with the camera blind (max centre error)', worst < LANE_OK_M, f'{worst:.2f} m'),
        (
            'keeps driving (does not stop for "no lane")',
            slowest > 0.5 and 'no lane' not in reasons,
            f'slowest {slowest:.1f} m/s, reasons {sorted(reasons)}',
        ),
        ('says it is holding the lane', 'lane hold' in reasons, f'{sorted(reasons)}'),
        ('slowly, on the map alone (under 4 m/s after the slowdown)', fastest <= 4.0, f'{fastest:.1f} m/s'),
    ]


def check_obstacle(gt, plan, text):
    moving = next((g for g in gt if g['v'] >= 4.0), None)
    if moving is None:
        return [('reached 4 m/s before the obstacle came', False, 'never')]
    obstacle_x = (
        moving['x'] + FRONT_M + OBSTACLE_AHEAD_M
    )  # where the supervisor put it (centre), in the ego lane heading east
    final = gt[-1]
    gap = obstacle_x - 0.25 - (final['x'] + FRONT_M)
    return [
        ('stopped', final['v'] < 0.1, f'{final["v"]:.2f} m/s'),
        ('stopped before the obstacle (gap 0.3 m or more)', gap >= 0.3, f'{gap:.2f} m'),
        ('and not absurdly far (gap under 10 m)', gap < 10.0, f'{gap:.2f} m'),
    ]


def check_follow(gt, plan, text):
    gaps = []
    for g in gt:
        lead = next((a for a in g['actors'] if a['id'] == 'SUMO_VEHICLE0'), None)
        if lead is not None and abs(lead['y'] - g['y']) < 2.0 and lead['x'] > g['x']:
            gaps.append((g['t'], (lead['x'] - 2.4) - (g['x'] + FRONT_M), g['v']))
    if not gaps:
        return [('had a lead car to follow', False, 'none seen')]
    closest = min(gaps, key=lambda c: c[1])
    moving = [c for c in gaps if c[2] > 1.0]
    mean_gap = sum(c[1] for c in moving) / len(moving) if moving else 99.0
    return [
        ('had a lead car to follow', len(gaps) > 100, f'{len(gaps)} samples'),
        ('never closer than 1.0 m to it', closest[1] >= 1.0, f'{closest[1]:.2f} m at {closest[0]:.1f} s'),
        ('keeps a gap while driving (mean 3-25 m)', 3.0 <= mean_gap <= 25.0, f'{mean_gap:.1f} m'),
    ]


def check_goal(road, offset, junctions):
    """The route checks, for a destination `offset` m into `road` (either of its lanes counts) after `junctions` junction entries."""

    def check(gt, plan, text):
        final = gt[-1]
        err = min(math.hypot(final['x'] - x, final['y'] - y) for x, y in road_point(road, offset))
        entered = entries(gt)
        return [
            (
                f'reached the destination ({road} +{offset:.0f} m, within 3 m)',
                err < 3.0,
                f'{err:.1f} m from it, stopped at ({final["x"]:.1f}, {final["y"]:.1f})',
            ),
            ('stopped there', final['v'] < 0.2, f'{final["v"]:.2f} m/s'),
            (
                f'entered {junctions} junctions',
                len({e[1] for e in entered}) >= junctions,
                ', '.join(f'{e[1]}@{e[0]:.0f}s' for e in entered),
            ),
            (
                'every entry on a legal light',
                all(legal(t, g) for t, _, g in entered),
                ', '.join(f'{j}:{"ok" if legal(t, g) else "RED"}' for t, j, g in entered),
            ),
        ]

    return check


ZEBRA_TRIGGER_M = 18.0  # the person steps out when the car's front is this close to the crossing's middle


def check_zebra(gt, plan, text):
    """A person steps off the kerb onto the crossing 4 m beyond J01 as the car comes out of it, and walks across the car's lane: the car stops short
    of the person (never closer than 1.5 m from the front), waits while the person is in its way, then goes on to its destination."""
    rows = [(g, next((a for a in g['actors'] if a['id'] == 'HIL_PED_ZEBRA'), None)) for g in gt]
    rows = [(g, a) for g, a in rows if a is not None]

    def local(g, a):  # the person in the car's frame: metres forward of the rear axle, metres left
        dx, dy = a['x'] - g['x'], a['y'] - g['y']
        return dx * math.cos(g['yaw']) + dy * math.sin(g['yaw']), -dx * math.sin(g['yaw']) + dy * math.cos(g['yaw'])

    walking = [
        (g, a)
        for g, a in rows
        if abs(a['y']) < T.HALF + 0.3 and a['y'] > -T.HALF - 0.3 and a.get('x') is not None and -70 < a['x'] < -58
    ]
    in_lane = [
        (g, a) for g, a in walking if abs(local(g, a)[1]) < 2.2 and 0.0 < local(g, a)[0] < 40.0
    ]  # in the car's way, ahead of it
    standing = [(g, a) for g, a in in_lane if g['v'] < 0.2]
    gaps = [local(g, a)[0] - FRONT_M for g, a in standing]
    contact = [
        (g['t'], local(g, a))
        for g, a in rows
        if g['v'] > 0.3 and -1.04 - 0.5 <= local(g, a)[0] <= FRONT_M + 0.5 and abs(local(g, a)[1]) <= 1.07 + 0.5
    ]
    crossed = any(a['y'] > T.HALF - 1.0 for _, a in rows)
    return [
        (
            'the person walked across the crossing',
            crossed and bool(walking),
            f'{len(walking)} samples on the road, north kerb reached: {crossed}',
        ),
        (
            'the car stopped for the person in its way',
            bool(standing),
            f'{len(standing)} samples standing with the person ahead',
        ),
        (
            'stopped at least 1.5 m short of the person',
            bool(gaps) and min(gaps) >= 1.5,
            f'smallest gap {min(gaps):.1f} m' if gaps else 'never stopped',
        ),
        ('never moved within 0.5 m of the person', not contact, f'{len(contact)} samples'),
    ] + check_goal('J01_J11', 20.0, 1)(gt, plan, text)


TAXI_RIDES = (
    'J21_J20,30.0',
    'J11_J12,30.0',
    'J22_J21,30.0',
    'J01_J02,30.0',
)  # the first is the route the car starts with, the others are sent when the passenger of the last has got out


def check_taxi(gt, plan, text):
    """Every ride ends within 3 m of its destination, standing, in order; no light run; the passenger of a ride got out (stood) before the next."""
    checks, after = [], 0.0
    for ride in TAXI_RIDES:
        road, offset = ride.split(',')
        points = road_point(road, float(offset))
        stands = [
            g
            for g in gt
            if g['t'] > after and g['v'] < 0.2 and min(math.hypot(g['x'] - x, g['y'] - y) for x, y in points) < 3.0
        ]
        checks.append(
            (
                f'ride to {road} +{float(offset):.0f} m: arrived and stood',
                bool(stands),
                f'at {stands[0]["t"]:.0f} s' if stands else 'never',
            )
        )
        if stands:
            after = stands[0]['t']
    entered = entries(gt)
    checks.append(
        (
            'every entry on a legal light',
            all(legal(t, g) for t, _, g in entered),
            f'{len(entered)} entries, '
            + ', '.join(f'{j}:{"ok" if legal(t, g) else "RED"}' for t, j, g in entered if not legal(t, g)),
        )
    )
    return checks


def check_route(gt, plan, text):
    final = gt[-1]
    # J00_J01 northbound right lane is x = -79 + 8.06 = -70.94; 40 m into the road from y = -68.25: y = -28.25 (rear axle)
    err = math.hypot(final['x'] + 70.94, final['y'] + 28.25)
    entered = entries(gt)
    return [
        (
            'reached the destination (within 3 m)',
            err < 3.0,
            f'{err:.1f} m from it, stopped at ({final["x"]:.1f}, {final["y"]:.1f})',
        ),
        ('stopped there', final['v'] < 0.2, f'{final["v"]:.2f} m/s'),
        ('entered 4 junctions', len({e[1] for e in entered}) >= 4, ', '.join(f'{e[1]}@{e[0]:.0f}s' for e in entered)),
        (
            'every entry on a legal light',
            all(legal(t, g) for t, _, g in entered),
            ', '.join(f'{j}:{"ok" if legal(t, g) else "RED"}' for t, j, g in entered),
        ),
    ]


JAMMED = (  # two cars broken down side by side in the middle of the road J11 -> J21, and nobody else
    '<routes>\n  <vType id="stuck" maxSpeed="3" lcStrategy="0" lcSpeedGain="0" lcKeepRight="0" lcCooperative="0"/>\n'
    + ''.join(
        f'  <vehicle id="stuck{i}" type="stuck" depart="0" departLane="{i}" departPos="18" departSpeed="0">\n    <route edges="J11_J21 J21_END_J21_E"/>\n'
        f'    <stop lane="J11_J21_{i}" endPos="20" duration="3000"/>\n  </vehicle>\n'
        for i in (0, 1)
    )
    + '</routes>\n'
)


def check_jam(gt, plan, text):
    on_it = [g for g in gt if T.HALF < g['x'] < T.SPACING - T.HALF and abs(g['y']) < T.HALF]
    notes = [r['map']['note'] for r in plan if r.get('map') and r['map'].get('note')]
    return check_goal('J21_END_J21_E', 20.0, 4)(gt, plan, text) + [
        (
            'planned a way round the blocked road',
            'new route (traffic)' in notes,
            ', '.join(dict.fromkeys(notes)) or 'no note',
        ),
        ('never drove on the blocked road', not on_it, f'{len(on_it)} samples on it'),
    ]


def check_new_destination(gt, plan, text):
    notes = [r['map']['note'] for r in plan if r.get('map') and r['map'].get('note')]
    return check_goal('J11_J10', 30.0, 2)(gt, plan, text) + [
        ('took the new destination', 'new route (destination)' in notes, ', '.join(dict.fromkeys(notes)) or 'no note')
    ]


SCENARIOS = {
    'lane_hold': dict(
        secs=120,
        end_s=5,
        check=check_lane_hold,
        env=dict(STOP_LINE='false', ROUTE_FROM='none', ROUTE_TO='none', HIL_END_AFTER_M=40),
    ),
    'signal': dict(
        secs=300,
        end_s=40,
        check=check_signal,
        env=dict(ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J01_J11,20.0', HIL_END_AFTER_M=95),
    ),
    'right_turn': dict(
        secs=300,
        end_s=40,
        check=check_right_turn,
        env=dict(ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J01_J00,20.0', HIL_END_AFTER_M=100),
    ),
    'left_turn': dict(
        secs=360,
        end_s=60,
        check=check_left_turn,
        env=dict(
            ROUTE_FROM='END_J01_W_J01_1,12.0',
            ROUTE_TO='J01_J02,20.0',
            HIL_END_AFTER_M=110,
            HIL_EGO_AT=f'{-T.SPACING - T.HALF - T.ARM - T.SPACING / 8:.2f},{-T.LANE_W / 2:.2f},0.0',
        ),
    ),
    'lane_change': dict(
        secs=420,
        end_s=70,
        check=check_lane_change,
        env=dict(
            ROUTE_FROM='END_J01_W_J01_0,4.0',
            ROUTE_TO='J01_J02,20.0',
            LANE_CHANGE='true',
            HIL_END_AFTER_M=110,
            HIL_EGO_AT='%.2f,%.2f,%.4f' % lane_pose('END_J01_W_J01_0', 4.0),
        ),
    ),
    'lane_change_wait': dict(
        secs=420,
        end_s=70,
        check=check_lane_change,
        rou=PASSER,
        env=dict(
            ROUTE_FROM='END_J01_W_J01_0,0.0',
            ROUTE_TO='J01_J02,20.0',
            LANE_CHANGE='true',
            HIL_END_AFTER_M=110,
            HIL_EGO_AT='%.2f,%.2f,%.4f' % lane_pose('END_J01_W_J01_0', 0.0),
        ),
    ),
    'emergency': dict(
        secs=150,
        end_s=5,
        check=check_emergency,
        env=dict(STOP_LINE='false', ROUTE_FROM='none', ROUTE_TO='none', ESTOP='3.0,8.0', HIL_END_AFTER_M=40),
    ),
    'lane_loss': dict(
        secs=120,
        end_s=5,
        check=check_lane_loss,
        env=dict(STOP_LINE='false', ROUTE_FROM='none', ROUTE_TO='none', LANE_BLACKOUT='3.0,9.0', HIL_END_AFTER_M=40),
    ),
    'obstacle': dict(
        secs=120,
        end_s=6,
        check=check_obstacle,
        env=dict(
            STOP_LINE='false', ROUTE_FROM='none', ROUTE_TO='none', HIL_OBSTACLE=OBSTACLE_AHEAD_M, HIL_END_AFTER_M=200
        ),
    ),
    'follow': dict(
        secs=240,
        end_s=40,
        check=check_follow,
        rou=LEAD_ONLY,
        env=dict(ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J11_J21,20.0', HIL_END_AFTER_M=160),
    ),
    'route_lefts': dict(
        secs=1700,
        end_s=70,
        check=check_goal('J02_J01', 40.0, 4),
        env=dict(
            ROUTE_FROM='END_J01_W_J01_1,12.0',
            ROUTE_TO='J02_J01,40.0',
            HIL_END_AFTER_M=900,
            HIL_EGO_AT='%.2f,%.2f,%.4f' % lane_pose('END_J01_W_J01_1', 12.0),
        ),
    ),
    'route_mixed': dict(
        secs=1200,
        end_s=70,
        check=check_goal('J21_J20', 30.0, 3),
        env=dict(ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J21_J20,30.0', HIL_END_AFTER_M=900),
    ),
    'route_rights': dict(
        secs=1200,
        end_s=70,
        check=check_goal('J10_J00', 30.0, 3),
        env=dict(ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J10_J00,30.0', HIL_END_AFTER_M=900),
    ),
    'route': dict(
        secs=1500,
        end_s=70,
        check=check_route,
        env=dict(ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J00_J01,40.0', HIL_END_AFTER_M=900),
    ),
    'taxi': dict(
        secs=1900,
        end_s=100,
        check=check_taxi,
        env=dict(
            ROUTE_FROM='END_J01_W_J01_0,12.0',
            ROUTE_TO=TAXI_RIDES[0],
            DEST_QUEUE=';'.join(TAXI_RIDES[1:]),
            DWELL_S=10,
            HIL_ZEBRA=ZEBRA_TRIGGER_M,
            HIL_END_AFTER_M=2500,
        ),
    ),
    'zebra': dict(
        secs=400,
        end_s=40,
        check=check_zebra,
        env=dict(
            ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J01_J11,20.0', HIL_ZEBRA=ZEBRA_TRIGGER_M, HIL_END_AFTER_M=95,
            HIL_END_ARRIVED_S=12,  # the car arrives before the person has reached the far kerb: let them finish
        ),
    ),
    'follow_fast': dict(
        secs=240,
        end_s=40,
        check=check_follow,
        rou=LEAD_ONLY.replace('maxSpeed="3"', 'maxSpeed="4.5"').replace('departSpeed="3"', 'departSpeed="4.5"'),
        env=dict(ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J11_J21,20.0', HIL_END_AFTER_M=160),
    ),
    'follow_acc': dict(
        secs=300,
        end_s=20,
        check=check_follow,
        rou=LEAD_THROUGH,
        env=dict(
            ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J21_END_J21_E,40.0', STOP_LINE='false', HIL_END_AFTER_M=260
        ),
    ),
    'taxi_click': dict(
        secs=1900,
        end_s=100,
        check=check_taxi,
        env=dict(
            ROUTE_FROM='END_J01_W_J01_0,12.0',
            ROUTE_TO=TAXI_RIDES[0],
            DASH_RIDES=';'.join(TAXI_RIDES[1:]),
            HIL_END_AFTER_M=2500,
        ),
    ),
    'jam': dict(
        secs=1500,
        end_s=70,
        check=check_jam,
        rou=JAMMED,
        env=dict(ROUTE_FROM='END_J01_W_J01_0,12.0', ROUTE_TO='J21_END_J21_E,20.0', HIL_END_AFTER_M=900),
    ),
    'new_destination': dict(
        secs=600,
        end_s=70,
        check=check_new_destination,
        env=dict(
            ROUTE_FROM='END_J01_W_J01_0,12.0',
            ROUTE_TO='J21_END_J21_E,20.0',
            DEST_AT='9.0,J11_J10,30.0',
            HIL_END_AFTER_M=500,
        ),
    ),
}


NET = SIM / 'worlds' / 'rdk_town_net' / 'sumo.net.xml'


def short_net(text):
    """SUMO's signal programs with the short plan's times (signal_plan.py); the lamps and the car's timetable take them from there."""
    times = {str(a): str(b) for a, b in zip(signal_plan.NORMAL, signal_plan.SHORT)}
    return re.sub(r'(<phase duration=")(\d+)(")', lambda m: m[1] + times[m[2]] + m[3], text)


def main(names):
    if os.environ.get('HIL_SIGNALS') != 'short':
        return run(names)
    normal = NET.read_text()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))  # a stopped suite must still put the normal road file back
    NET.write_text(short_net(normal))
    try:
        return run(names)
    finally:
        NET.write_text(normal)


def run(names):
    out = SIM / 'data' / 'suite' / time.strftime('%m%d_%H%M%S')
    out.mkdir(parents=True)
    lines, failed = [], 0
    for name in names or SCENARIOS:
        spec = SCENARIOS[name]
        folder, text, took = drive(name, out, spec['secs'], spec['end_s'], rou=spec.get('rou'), **spec['env'])
        if folder is None:
            lines += [f'== {name}: NO RUN', text]
            failed += 1
            continue
        gt, plan = load(folder)
        global CHANGING
        CHANGING = any(r.get('lane_change') == 'moving' for r in plan)  # the car itself set out to change lanes
        checks = common(gt, text) + switched_on(plan, spec['env']) + spec['check'](gt, plan, text)
        failed += sum(not ok for _, ok, _ in checks)
        if all(ok for _, ok, _ in checks) and not os.environ.get(
            'KEEP_HEADS'
        ):  # the signal heads' pictures are kept only for a scenario that failed (or KEEP_HEADS=1)
            shutil.rmtree(out / f'{name}_heads', ignore_errors=True)
        lines.append(f'== {name}  ({took:.0f} s wall, {folder.name})')
        lines += [f'   {"ok  " if ok else "FAIL"} {what}: {detail}' for what, ok, detail in checks]
        print('\n'.join(lines[-len(checks) - 1 :]), flush=True)
    (out / 'report.txt').write_text('\n'.join(lines) + f'\n\n{failed} check(s) failed\n')
    print(f'\n{failed} check(s) failed -> {out / "report.txt"}')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
