"""A simulated car follows the map's paths through junctions with the car's own path steering: how far does it stray?
Junction movements of both worlds (sampled), at the speed of the drives, the lane fit the car measures at the stop being a
straight line (so a lane that is bending at the stop point is left out: the test would hand the car a wrong lane).
python3 tests/test_path_follow.py [verbose]"""

import math
import os
import random
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from guidance import Guide  # noqa: E402
from junction import Crossing  # noqa: E402
from junction_vision import GREEN, RED  # noqa: E402
from lane_geom import MAX_STEER_RAD  # noqa: E402
from route_map import RouteMap  # noqa: E402

WHEELBASE_M, DT, SPEED = 2.995, 0.05, 5.5
verbose = len(sys.argv) > 1


def follow(step, start_offset_m=0.3, heading_error=0.0):
    """Drive one junction movement; -> (largest distance from the map's path, where the run ended)."""
    lane = step.lane
    shape = lane.shape
    arc = [0.0]
    for p, q in zip(shape, shape[1:]):
        arc.append(arc[-1] + math.hypot(q[0] - p[0], q[1] - p[1]))
    line_x = 4.4  # the car stops 4.4 m behind its stop line; the lane's end is stop_back_m beyond the line
    back = line_x + lane.stop_back_m
    s_car = arc[-1] - back

    def lane_at(sd):
        for i in range(1, len(shape)):
            if arc[i] >= sd:
                f = (sd - arc[i - 1]) / ((arc[i] - arc[i - 1]) or 1.0)
                return (
                    shape[i - 1][0] + (shape[i][0] - shape[i - 1][0]) * f,
                    shape[i - 1][1] + (shape[i][1] - shape[i - 1][1]) * f,
                )
        return shape[-1]

    here, ahead = lane_at(s_car), lane_at(s_car + 3.0)
    yaw_car = (
        math.atan2(ahead[1] - here[1], ahead[0] - here[0]) + heading_error
    )  # the lane's direction where the car stands
    x = here[0] - start_offset_m * math.sin(yaw_car - heading_error)
    y = here[1] + start_offset_m * math.cos(yaw_car - heading_error)
    th = yaw_car
    c = Crossing()
    c.state = 'waiting'
    for i in range(6):
        c.see_signal(RED, t=0.1 * i)
    # what the car measures: its lane (offset and heading relative to the car) at the stop
    fit = (-start_offset_m / math.cos(heading_error), math.tan(-heading_error), 0.0, lane.width / 2)
    points, half = Guide.path(step, line_x, fit)
    c.see_map_path(points, half)
    c.see_signal(GREEN, t=2.0)
    assert c.state.value == 'crossing', c.state
    exit_path, run = [], 0.0
    for p, q in zip(step.to_lane.shape, step.to_lane.shape[1:]):  # the exit lane for the 40 m the guidance carries on
        exit_path.append(tuple(p))
        run += math.hypot(q[0] - p[0], q[1] - p[1])
        if run >= 40.0:
            exit_path.append(tuple(q))
            break
    else:
        exit_path.append(tuple(step.to_lane.shape[-1]))
    path = [tuple(p) for p in shape[-6:]] + [tuple(p) for p in step.link.via] + exit_path
    # the pose in the crossing's own frame starts at (0, 0, 0): world pose is kept separately
    wx, wy, wth, vel, steer_state, worst = x, y, th, 0.0, 0.0, 0.0
    travelled, t = 0.0, 0.0
    while travelled < back + step.link.length + 18.0 and t < 40.0:
        vel = min(SPEED, vel + 1.5 * DT)
        command = c.path_steering(vel)
        command = 0.0 if command is None else command
        steer_state += (command - steer_state) * min(1.0, DT / 0.25)  # the steering lags its command
        steer = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer_state))
        ds, dth = vel * DT, vel * DT * math.tan(steer) / WHEELBASE_M
        wth += dth
        wx, wy = wx + ds * math.cos(wth), wy + ds * math.sin(wth)
        c.move_by(ds, dth, vel)
        travelled += ds
        t += DT
        worst = max(worst, polyline_distance((wx, wy), path))
    return worst, (wx, wy)


def polyline_distance(p, pts):
    best = 1e9
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        length2 = (bx - ax) ** 2 + (by - ay) ** 2 or 1.0
        t = max(0.0, min(1.0, ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / length2))
        best = min(best, math.hypot(p[0] - ax - t * (bx - ax), p[1] - ay - t * (by - ay)))
    return best


def bends_at_stop(lane):
    """Does the lane turn by more than 3 degrees around the stop point (6 m before to 2 m beyond it)?"""
    shape, arc = lane.shape, [0.0]
    for p, q in zip(shape, shape[1:]):
        arc.append(arc[-1] + math.hypot(q[0] - p[0], q[1] - p[1]))

    def heading(sd):
        for i in range(1, len(shape)):
            if arc[i] >= sd:
                return math.atan2(shape[i][1] - shape[i - 1][1], shape[i][0] - shape[i - 1][0])
        return math.atan2(shape[-1][1] - shape[-2][1], shape[-1][0] - shape[-2][0])

    stop = arc[-1] - lane.stop_back_m
    d = heading(stop + 2) - heading(stop - 6)
    turn = abs(math.atan2(math.sin(d), math.cos(d)))
    return turn > math.radians(3)


results = []
for world in ('sf', 'city'):
    m = RouteMap.load(os.path.join(ROOT, 'config', 'maps', f'{world}_map.json'))
    cases = []
    for lane in m.lanes.values():
        if lane.stop_back_m > 0 and lane.length > 30 and not bends_at_stop(lane):
            for link in m.next[lane.id]:
                if link.dir in ('s', 'r', 'l'):
                    cases.append((lane, link))
    random.Random(3).shuffle(cases)
    for lane, link in cases[:24]:
        route = m.route(lane.id, 0.0, m.lanes[link.to].road, 10.0)
        if route is None:
            continue
        step = Guide(route).current()
        if step is None or step.link is not link:
            continue
        for offset, heading in ((0.3, 0.0), (-0.4, 0.04)):
            worst, _ = follow(step, offset, heading)
            results.append((worst, world, lane.id, link.dir, offset))
            if verbose:
                print(
                    f'{world} {lane.id} {link.dir}: offset {offset:+.1f} m, heading {heading:+.2f}: strays up to {worst:.2f} m'
                )
straight = [r for r in results if r[3] == 's']
turns = [r for r in results if r[3] in ('l', 'r') and not (r[1] == 'sf' and r[3] == 'r')]
corners = [r for r in results if r[1] == 'sf' and r[3] == 'r']
print(f'{len(results)} junction movements followed (sampled):')
print(f'  straight on:         {len(straight)} runs, worst {max(r[0] for r in straight):.2f} m')
print(f'  city turns:          {len(turns)} runs, worst {max(r[0] for r in turns):.2f} m')
print(
    f"  SF right turns:      {len(corners)} runs, worst {max(r[0] for r in corners):.1f} m (corner radius about 3 m, below the car's 5.5 m)"
)
assert len(straight) >= 12 and len(turns) >= 6
assert max(r[0] for r in straight) < 1.2, straight
assert max(r[0] for r in turns) < 3.5, turns
print('path following checks passed')
