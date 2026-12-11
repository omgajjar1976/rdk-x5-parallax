"""The map's prediction of the next stop line (guidance.Guide.expected_line): it is where the stop lines are painted, chained from the
junction behind along the odometer, and with it the car stops at a line the camera never sees (a car ahead covers the paint).
Python and C++ agree. python3 tests/test_expected_line.py"""

import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
from guidance import Guide, LanePose  # noqa: E402
from junction import Crossing, Stage  # noqa: E402
from route_map import RouteMap  # noqa: E402

MAP = os.path.join(ROOT, 'config', 'maps', 'town_map.json')
route = RouteMap.load(MAP).route('END_J01_W_J01_0', 12.0, 'J00_J01', 40.0)
guide = Guide(route, 12.0)

# first junction: the lane is 48.75 m, its line 8.75 m before the end, the car 12 m along: the line is 28 m ahead of the rear axle
assert abs(guide.expected_line(0.0, None) - 28.0) < 1e-9
assert abs(guide.expected_line(3.0, None) - 28.0) < 1e-9  # the line's place on the odometer does not move with the car
# the next: 79 m on (stop line to stop line of two junctions 79 m apart), from the line behind
guide.advance()
assert guide.expected_line(120.0, None) is None  # nothing to measure from
assert abs(guide.expected_line(120.0, 28.0) - (28.0 + 79.0)) < 1e-6, guide.expected_line(120.0, 28.0)

# the camera never sees the line: the car stops short of the predicted one (its front 0.5 m + 1.5 m of uncertainty before it) and waits there
c = Crossing()
assert c.approach.remaining(0.0) is None  # no prediction: nothing to stop for
c.expect_line(28.0)
assert c.approach.remaining(0.0) is None  # far away: the camera's own sighting comes first
python_stop = None
for _ in range(400):
    cap = c.speed_cap()
    speed = min(5.5, cap) if cap is not None else 5.5
    c.move_by(speed * 0.05, 0.0, speed)
    if c.state == Stage.WAITING:
        python_stop = (c.odo, c.approach.line)
        break
assert python_stop is not None and abs(python_stop[1] - 28.0) < 1e-9 and 21.5 < python_stop[0] < 22.5, python_stop
# the way the car drives through a junction, from its stop point to the start of the next lane: 8.75 m + the junction's 21.5 m straight on, the
# left turn's 20.5 m drawn path likewise; a right turn as the 6 m arc it drives (not the 4.33 m the map draws): from the stop point
# 11.44 m to the corner of the two lanes, the arc 6 m x 90 degrees between tangent points 6 m either side of it, the last of them 6 - 2.69 m
# into the exit lane
right_arc = (11.44 - 6.0) + 6.0 * math.pi / 2 - (6.0 - 2.69)
assert (
    abs(
        Guide.transit_m(Guide(RouteMap.load(MAP).route('END_J01_W_J01_0', 12.0, 'J01_J11', 20.0), 12.0).current())
        - 30.25
    )
    < 1e-6
)
assert (
    abs(
        Guide.transit_m(Guide(RouteMap.load(MAP).route('END_J01_W_J01_1', 12.0, 'J01_J02', 20.0), 12.0).current())
        - 29.27
    )
    < 1e-6
)
assert (
    abs(
        Guide.transit_m(Guide(RouteMap.load(MAP).route('END_J01_W_J01_0', 12.0, 'J01_J00', 20.0), 12.0).current())
        - right_arc
    )
    < 0.05
)
# the destination: after the last junction movement, measured from that junction's line. The last movement is J00's right turn, the goal
# 40 m into the road J00_J01
trip = Guide(route, 12.0, 40.0)
assert trip.goal_position(28.0) is None  # junctions to go
while trip.current():
    trip.advance()
assert trip.goal_position(None) is None
last_line = 28.0 + 3 * 79.0
goal = trip.goal_position(last_line)
assert abs(goal - (last_line + right_arc + 40.0)) < 0.05, goal
short = Guide(RouteMap.load(MAP).route('END_J01_W_J01_0', 12.0, 'END_J01_W_J01', 30.0), 12.0, 30.0)
assert abs(short.goal_position(None) - 18.0) < 1e-9  # no junction: 30 m - 12 m from where it started

# the car's pose in its lane: the median of the fits 5 to 30 m before the line; the one at the line (-0.07 rad) and the far one do not count
pose = LanePose()
for to_line, fit in (
    (40, (9, 9, 0, 2)),
    (25, (0.0, 0.01, 0, 2.7)),
    (20, (0.1, -0.02, 0, 2.7)),
    (12, (0.05, 0.0, 0, 2.7)),
    (3, (0.41, -0.07, 0, 2.7)),
):
    pose.see(to_line, fit)
assert pose.fit((0.41, -0.07, 0.0, 2.67)) == (0.05, 0.0, 0.0, 2.67), pose.fit((0.41, -0.07, 0.0, 2.67))
assert LanePose().fit((1, 2, 3, 4)) == (1, 2, 3, 4)  # nothing taken in the window: the newest fit
# a car standing in the window (25 s behind a lead car) adds one sample, not hundreds: the drive-in samples decide
standing = LanePose()
for to_line in (28, 26, 24, 22, 20, 18):
    standing.see(to_line, (0.0, 0.0, 0.0, 2.7))
for _ in range(300):
    standing.see(17.0, (0.0, 0.08, 0.0, 2.7))
assert len(standing.fits) == 7 and standing.fit((9, 9, 9, 9))[1] == 0.0, standing.fits

# a right turn from the outer lane is drawn with a 2.7 m radius, the car steers 5.5 m at the tightest: the guide drives an arc of 6 m that
# ends on the exit lane's centre and leaves a left turn (13 m radius) alone
turn_route = RouteMap.load(MAP).route('END_J01_W_J01_0', 12.0, 'J01_J00', 20.0)
turn_step = Guide(turn_route, 12.0).current()
turn_points, turn_half = Guide.path(turn_step, 4.4, (0.0, 0.0, 0.0, 2.7))
turn_stop, turn_yaw, _ = Guide._anchor(turn_step.lane)
driven, arc_end = Guide.turn_path(turn_step, turn_stop, turn_yaw)
arc = driven[1 : arc_end + 1]
radius = [
    math.dist(a, c)
    * math.dist(a, b)
    * math.dist(b, c)
    / (4 * abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2)
    for a, b, c in zip(arc, arc[1:], arc[2:])
]
assert radius and 5.9 < min(radius) and max(radius) < 6.1, radius  # was 2.7 m drawn
assert turn_points[-1][1] < -50.0, turn_points[-1]  # leaves down the exit lane
exit_x = [p[0] for p in turn_points if p[1] < -20.0]
assert exit_x and max(exit_x) - min(exit_x) < 0.05, exit_x  # a straight line down the exit lane's centre
left_step = Guide(RouteMap.load(MAP).route('END_J01_W_J01_1', 12.0, 'J01_J02', 20.0), 12.0).current()
assert Guide.turn_path(left_step, (-98.5, -2.69), 0.0) is None  # drawn wide enough: the map's own path
assert Guide.turn_path(Guide(route, 12.0).current(), (-98.5, -8.06), 0.0) is None  # straight on


# the speed the bend of the held path ahead allows: none on a straight path, about 2.7 m/s for the 7 m arc
def cap_of(path):
    w = Crossing()
    w.approach.see(10.0, 0.0, 0.0, True)  # a line 10 m ahead, driven up to and stood at
    w.approach.see(10.0, 0.0, 0.2, True)
    w.move_by(5.6, 0.0, 0.0)
    for i in range(6):
        w.see_signal(1, t=0.1 * i)
    w.see_map_path(path, 1.75)
    w.see_signal(3, t=2.0)
    assert w.state == Stage.CROSSING
    return w.curve_speed_cap(), w.speed_cap()


assert cap_of([(float(x), 0.0) for x in range(0, 70, 2)]) == (None, None)
python_cap, crossing_cap = cap_of(turn_points)
assert 2.0 < python_cap < 3.3 and crossing_cap == python_cap, python_cap
# a car finishing the turn: at the arc's end, the bend just behind it still counts; 8 m on, on the straight, it does not
w = Crossing()
w.approach.see(10.0, 0.0, 0.0, True)
w.approach.see(10.0, 0.0, 0.2, True)
w.move_by(5.6, 0.0, 0.0)
for i in range(6):
    w.see_signal(1, t=0.1 * i)
w.see_map_path(turn_points, 1.75)
w.see_signal(3, t=2.0)
end = next(
    i for i in range(len(w.path) - 1) if abs(w.path[i][0] - w.path[i + 1][0]) < 1e-6
)  # the first point on the straight exit lane
for index, expected in ((end - 1, True), (end + 8, False)):
    w.x, w.y = w.path[index]
    w.th = math.atan2(w.path[index + 1][1] - w.path[index][1], w.path[index + 1][0] - w.path[index][0])
    assert (w.curve_speed_cap() is not None) == expected, (index, w.curve_speed_cap())


# rolling through a green: a Python run of the same scene as the C++ check prints (never stopped at the line, in at the front's arrival)
def scene(line):
    w = Crossing()
    w.approach.see(line, 0.0, 0.0, True)
    w.approach.see(line, 0.0, 0.2, True)
    w.see_map_path([(float(x), 0.0) for x in range(0, 120, 2)], 1.75)
    return w


roll = scene(20.0)
roll.move_by(0.0, 0.0, 5.5)
for k in range(25):
    roll.see_signal(3, 0, 0.1 * k)
assert roll.speed_cap() is None
while roll.state == Stage.APPROACH:
    roll.move_by(0.5, 0.0, 5.5)
    roll.see_signal(3, 0, roll.t + 0.1)
roll_odo = round(roll.odo, 2)
assert roll.state == Stage.CROSSING

# a short block: the next junction's line is told while the last is still being left, and the car is ready for it 45 m before it, not 25 m
# after the last one's start (which on a 79 m grid is past the line)
short = Crossing()
short.approach.expected = 5.0  # (the last junction's own prediction is still there)
short.state = Stage.DONE
short.start = 0.0
short.expect_line(60.0)
assert short.approach.expected == 5.0 and short.pending_line == 60.0  # the last junction's own value is left alone
short.move_by(10.0, 0.0, 5.0)  # 50 m before it: not yet
assert short.state == Stage.DONE
short.move_by(6.0, 0.0, 5.0)  # 44 m before it: ready, the line is the one told
assert short.state == Stage.APPROACH and short.approach.expected == 60.0 and short.pending_line is None, (
    short.state,
    short.approach.expected,
)

# a junction passed: the next one is measured from its line
c.reset()
assert c.last_line == 28.0 and c.approach.expected is None

lib = os.path.join(ROOT, 'cpp_build', 'libparallax_core.a')
if not os.path.exists(lib):
    print('Python ok; C++ skipped: not built (tools/build_cpp.sh)')
    raise SystemExit(0)
with tempfile.TemporaryDirectory() as tmp:
    exe = os.path.join(tmp, 'check')
    flags = subprocess.run(
        ['pkg-config', '--cflags', '--libs', 'opencv4'], capture_output=True, text=True
    ).stdout.split()
    build = subprocess.run(
        [
            'g++',
            '-std=c++17',
            '-O1',
            '-I',
            os.path.join(ROOT, 'cpp', 'include'),
            os.path.join(ROOT, 'tests', 'cpp', 'expected_line_check.cpp'),
            lib,
            '-o',
            exe,
            *flags,
        ],
        capture_output=True,
        text=True,
    )
    assert build.returncode == 0, build.stderr[-2000:]
    out = subprocess.run([exe, MAP], capture_output=True, text=True, check=True).stdout.split('\n')
assert [float(v) for v in out[:2]] == [28.0, 28.0], out
assert out[2] == 'none' and abs(float(out[3]) - 107.0) < 1e-3, out
stage, odo, line = out[4].split()
assert stage == 'waiting' and abs(float(odo) - python_stop[0]) < 1e-3 and float(line) == 28.0, out
assert out[5] == 'none' and out[6] == 'none', out
assert abs(float(out[7]) - goal) < 1e-3 and abs(float(out[8]) - 18.0) < 1e-3, out
assert [float(v) for v in out[9].split()] == [0.05, 0.0, 0.0, 2.67], out
assert out[13] == '0 crossing %.2f' % roll_odo and out[14] == '1 1 ' and out[15] == 'waiting waiting crossing', (
    out[13:16],
    roll_odo,
)
cpp_turn = [float(v) for v in out[10].split()]
assert int(cpp_turn[0]) == len(turn_points) and abs(cpp_turn[1] - turn_half) < 1e-3, (cpp_turn, len(turn_points))
assert out[11] == 'none' and abs(float(out[12]) - python_cap) < 1e-3, out
for k, i in enumerate((0, len(turn_points) // 3, len(turn_points) // 2, len(turn_points) - 1)):
    assert (
        abs(cpp_turn[2 + 2 * k] - turn_points[i][0]) < 2e-3 and abs(cpp_turn[3 + 2 * k] - turn_points[i][1]) < 2e-3
    ), (k, cpp_turn, turn_points[i])
watch_fields = out[16].split()
assert (
    abs(float(watch_fields[0]) - 5.0) < 1e-3
    and int(watch_fields[1]) == 7
    and abs(float(watch_fields[2]) - 4.5) < 1e-3
    and int(watch_fields[3]) == 0
), out[16]
print('expected line ok (Python = C++)')
