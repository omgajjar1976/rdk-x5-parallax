# Dashboard: everything one run shows, in one window

![The dashboard while the RDK X5 waits for a pedestrian](media/stills/parallax_dashboard.jpg)

A drive with the board in the loop ([video](media/videos/07_dashboard_board_drive.mp4), 31 s); car, cameras and road are simulated.

![The dashboard during that drive](media/gifs/dashboard_board_drive.gif)

`tools/dashboard.py` is a viewer for the laptop. It only subscribes to the topics the car already publishes, so it adds
nothing to the board's work and no extra images cross the link. The boxes, lane and distances are drawn here from the
small detection messages the board sends back.

```
tools/dashboard.sh --gt sim/data/drive/<run>/gt.jsonl          # next to a running simulation
DASH=1 sim/scenarios/drive_test.sh 120 city                    # starts it with the run (TARGET=laptop or the board)
```

| Part of the window (1920x1080) | Source |
|---|---|
| Header and six tiles | planner state; perception time, image-to-command delay, frame rate, simulation speed, car speed, gap ahead |
| What the car sees | left camera with every detection, its stereo distance (and the true one), and the measured lane region. The region comes from the lane fit, not from a segmentation network |
| Left, right, depth | the stereo pair the car gets, and the simulator's own depth image, shown as truth only |
| Lane from above | measured lane (green) against the true lane (violet), with the offset at 7-12 m |
| Distance vs truth | measured against truth per object, and the error in three distance bands |
| Three charts | perception time (total, model, stereo), image-to-command delay, car and commanded speed |
| Planner and safety | state, reason, speed sent, nearest object in the lane, e-stop, steering |

Truth comes from the simulator's `gt.jsonl` and is **only shown, never fed back**. Vehicles are compared at their rear
bumper, people at their centre. A box with no real object behind it (a false detection) gets no truth. The car's own
bonnet is drawn grey and left out, as the planner does.

## Recording
Off unless asked for. `--record` (or key `r`) starts an mp4 in `sim/data/dashboard/`; it stops by itself after
`--max-record-min` (default 5) and `r` stops it earlier. Keys: `q` quit, `s` screenshot, `p` freeze, `f` full screen.
`--webots` swaps the right-camera card for a capture of the Webots window; the two windows must not overlap (the
capture takes whatever is on screen), so use two monitors or put them side by side.

## Where it runs
On the laptop. With the board in the loop it listens on the wired link (`MODE=board`, `LINK=eth|usb`, set by
`drive_test.sh`). The board's load is unchanged. Tried against the RDK X5 over Ethernet on 4 December (C++ version).

## C++ version
`DASH_CPP=1` (with `tools/dashboard.sh`, or `DASH=1 DASH_CPP=1` for a drive) runs the same window written with Qt 6 and
rclcpp, in `tools/dashboard_cpp/`. The launcher builds it the first time (`tools/dashboard.sh --build-only` only builds);
it needs the Qt 6, OpenCV and ROS 2 development packages and the message workspace in `sim/standin/ros_ws`. Same panels,
options and keys. `tests/test_dash_cpp.py` checks that its helpers give the same results as the Python ones.

| Laptop stand-in, 4 Dec, plugged in, virtual display; both dashboards watching the same drive | Python | C++ |
|---|---|---|
| CPU, not recording (share of one core) | 102 % | 35 % |
| CPU, recording | 117 % | 88 % |
| Memory | 239 MB | 212 MB (about 80 MB its own, the rest shared libraries) |
| Drawing one frame | 43 ms (offline) | 19 ms (live) |

One 30 s sample each. Not yet measured on a real screen or on a weaker laptop.

## Cost to the laptop
Drawing a frame takes about 43 ms of one core (offline measurement), at up to 12 frames a second.

Laptop stand-in, 4 Dec, the same drive on a virtual display, one run each:

| | Model time per frame after warm-up | Image to command, real time, median / p95 |
|---|---|---|
| Plugged in, dashboard open and recording | 12-15 ms | 180 / 315 ms |
| Plugged in, no dashboard | 12-14 ms | 176 / 269 ms |

**Run it plugged in.** On battery, three runs with the dashboard slowed the stand-in model to 300 ms and more after
about 25 s while the GPU sat at its idle clock; the one battery run without the dashboard stayed at 12 ms.
