# Parallax Town: map routes, connected signals, traffic and replanning

Everything here runs in the car's own nodes (C++, with a Python reference) and is driven and scored in the simulated town
(`sim/scenarios/town_suite.py`). What stands in for real-world services is marked **simulated**.

## The car's map

`config/maps/town_map.json`: lanes, turns through junctions, signal head positions. A turn may end in either lane of the road turned
into. A route may include a lane change before a turn ([how the car does it](architecture.md#changing-lanes)). With `lane_change:=false` the car
keeps its lane, and eight lanes that only lead out of town cannot reach destinations behind them.

## Signal timetable (simulated V2I)

`/v2x/signal_plan` (1 Hz): each movement's green windows in the junctions' common 56 s cycle, a simplification of the SPaT message
real connected signals send (`src/signal_timing.py`). The car uses it to:

- **choose routes** by the wait at each signal for the time it would get there;
- **show a countdown** on the dashboard;
- **arrive on a green**: ease off (not below 2.5 m/s) while the next signal is red and about to turn;
- **confirm the camera at the line**: a green the camera reads is taken without having watched it change only if the timetable also
  says green with at least 4 s left, and never when the timetable says otherwise.

The timetable never moves the car by itself: the camera has the last word.

## Traffic (simulated service)

`/v2x/traffic`: roads where a vehicle has stood for 10 s more than 25 m short of the lane's end (a queue at a light stands at the end):
`sim/controllers/ros_bridge/traffic_feed.py`. A real car would get this from a traffic provider.

## Replanning while driving

`src/replan.py`. Where the car is comes from its route and odometer. A new route is taken for a new destination
(`/v2x/destination`, "road,metres") or a traffic report, only if the car can follow it: no u-turn, a lane change only with room for
it, decided at least 20 m before the next junction. For the same destination it changes only for a gain of 10 s or more.

## Dashboard

The small map on the camera picture shows where the car believes it is (green), the route, the destination (amber) and reported
blockages (red). Click it, or press `M`, for the large map; click a road to send it as the new destination.

## Test drives

| Scenario | Checks |
|---|---|
| `new_destination` | a destination sent at 9 s: new route, arrives there |
| `jam` | two cars broken down on the road ahead: goes round, never enters it, arrives |

`python3 sim/scenarios/town_suite.py` runs these and the twelve driving scenarios.
