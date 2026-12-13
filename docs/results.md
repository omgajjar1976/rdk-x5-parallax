# Perception, safety and speed results

[Back to the project](../README.md)

## Demos

In every video the lower-left window shows what the **RDK X5 logged during that run** (boxes, stereo distances, planner
state), drawn over the simulator's camera view. The middle-left window is the simulator's ground-truth depth, used only
for scoring. Videos play in simulator time.

<table>
<tr>
<td width="50%"><img src="media/gifs/waiting_pedestrian.gif" alt="A person waits beside the lane and the car approaches with care"></td>
<td width="50%"><img src="media/gifs/random_traffic.gif" alt="Random traffic with a crossing pedestrian, a van and a parked car"></td>
</tr>
<tr>
<td align="center"><sub><b>Person waiting beside the lane</b></sub></td>
<td align="center"><sub><b>Random traffic scene</b></sub></td>
</tr>
<tr>
<td><img src="media/gifs/lead_car.gif" alt="A lead car drives ahead and stops; the car stops behind it"></td>
<td><img src="media/stills/dashboard_full.jpg" alt="Full view of one frame with the three windows"></td>
</tr>
<tr>
<td align="center"><sub><b>Lead car that stops</b></sub></td>
<td align="center"><sub><b>The full view</b></sub></td>
</tr>
</table>

| Full video | Shows |
|---|---|
| [Pedestrian crossing](media/videos/01_pedestrian_crossing.mp4) | Stop for a crossing pedestrian, drive on, stop behind a parked car |
| [Emergency stop](media/videos/02_emergency_stop.mp4) | E-stop pressed and reset. The safety node overrides the planner, so the window still shows the planner's own command |
| [Camera loss](media/videos/03_camera_loss.mp4) | Images stop: the planner goes to FAULT and brakes, then recovers |
| [Lead car](media/videos/04_lead_car.mp4) | A car ahead drives and stops |
| [Random traffic](media/videos/05_random_traffic.mp4) | A random scenario with traffic |
| [Waiting pedestrian](media/videos/06_waiting_pedestrian.mp4) | A person waits beside the lane, then walks on |

### Perception views

<table>
<tr>
<td width="50%"><img src="media/stills/board_detections_traffic.jpg" alt="Board detections in traffic: bus, person and cars with distances"></td>
<td width="50%"><img src="media/stills/board_detections_crossing.jpg" alt="Board detections at the crossing"></td>
</tr>
<tr>
<td align="center"><sub><b>Board detections with distance</b> in traffic</sub></td>
<td align="center"><sub><b>Board detections with distance</b> at the crossing</sub></td>
</tr>
<tr>
<td><img src="media/stills/sim_camera_view.jpg" alt="Simulator left camera"></td>
<td><img src="media/stills/sim_ground_truth_depth.jpg" alt="Simulator ground-truth depth"></td>
</tr>
<tr>
<td align="center"><sub><b>Simulator camera</b> sent to the board</sub></td>
<td align="center"><sub><b>Ground-truth depth</b> from the simulator, for scoring</sub></td>
</tr>
</table>

**Dense depth with StereoNet on the BPU** (evaluated on saved simulator frames; the driving loop uses per-box distance):

<img src="media/stills/depth_comparison.jpg" alt="Left camera, ground-truth depth and StereoNet depth computed on the RDK X5">

### Simulator worlds

<table>
<tr>
<td width="50%"><img src="images/09_sim_city.jpg" alt="City world with a crossing, pedestrians and traffic"></td>
<td width="50%"><img src="images/10_sim_sf.jpg" alt="San Francisco world with traffic"></td>
</tr>
<tr>
<td align="center"><sub><b>City</b>: used for every driving scenario</sub></td>
<td align="center"><sub><b>San Francisco</b>: larger scene for camera and perception tests</sub></td>
</tr>
</table>

## Results

### Board in the loop: scripted safety tests

RDK X5 driving the simulated car over USB, straight road, 20 km/h set speed, recorded 28 November 2026.

| Test | Result |
|---|---|
| 10 repeats of the crossing + parked-car drive | No collisions in the 10 drives |
| Gap kept to the crossing pedestrian | 7.8 – 8.5 m |
| Final stop behind the parked car | 3.5 – 3.7 m |
| Empty road | Stayed in DRIVE after start-up |
| Emergency stop | Zero command at the car 130 ms after the press, at rest 3.6 m later; drove again after reset (simulator time) |
| Camera loss | FAULT after 0.48 s, zero command after 0.53 s; drove again when images returned (simulator time) |

The current code, which includes later planner refinements, passed all 15 test files on the board and a live board drive
over Ethernet on 30 November 2026.

### Stereo distance in C++

A small C++ library (no dependencies, one thread) gives the same distances as the Python version.
Full method, raw outputs and scripts: **[benchmarks](benchmarks.md)**.

| Measure, 30 November 2026 | Python | C++ |
|---|---|---|
| Stereo per frame on the board, 89 simulator frames, median (alone) | 32.7 ms on 8 threads | **2.2 ms on 1 thread** |
| Perception node per frame, driving | 87 ms | **50 ms** |
| Results per second, driving | 9.9 | **13.6** |
| Image-to-command delay, 95th percentile, simulator time | 190 ms | **120 ms** |
| Same, real time | 233 ms | **135 ms** |

Driving figures: 5 drives with Python and 3 with C++ of the same scripted scene; the later [run of all 21 scenarios](benchmarks.md#the-town-suite-on-the-board) is the current record.

### Board pipeline speed-up

Same board and simulator, 27 November 2026.

| Measure | Before | After |
|---|---|---|
| Perception time per result (parallel stereo) | 171 ms | **88 ms** |
| Results per second | 5.4 | **9.4** |
| Image-to-command delay, 95th percentile, real time | 602 ms | **292 ms** |
| Longest gap between results, simulator time | 340 ms | **160 ms** |
| Simulator link round trip (NV12 transfer, test set-up only) | 37 ms | **11 ms** |

### Simulator link: USB and gigabit Ethernet

Raw TCP between the PC and the board, 30 November 2026. This speeds up the test bench; a robot with its own camera has no
such transfer.

| Measure | USB | Ethernet |
|---|---|---|
| PC to board | 233 Mbit/s | **941 Mbit/s** |
| One NV12 stereo pair (0.68 MB), median | 23.5 ms | **5.9 ms** |

While driving, `hrut_somstatus` samples showed a median BPU load of 29 % and at most 56 °C.

### Real camera: distance against a tape measure

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figures/accuracy_dark.png">
  <img src="figures/accuracy_light.png" alt="Stereo distance vs tape measure: box 60.9 cm, cup 60.4 cm, bottle 59-62 cm at 60 cm true; transparent bottle 30.0-31.5 cm at 30 cm true">
</picture>

<details>
<summary><b>Accuracy table and notes</b></summary>

| Object | True | Measured | Error | Notes |
|---|---|---|---|---|
| RDK X5 box | 60 cm | 60.9 cm | +0.9 cm (+1.5 %) | 5 frames, sd 0.00 px; board frames analysed offline |
| Cup | 60 cm | 60.4 cm | +0.4 cm | YOLO11m box, final settings |
| Coca-Cola bottle | 60 cm | 59–62 cm | ≤ 2 cm | live, across matcher settings |
| Transparent bottle | 30 cm | 30.0–31.5 cm | ≤ 1.5 cm | live; background shows through, IQR 9–15 px |
| Three boxes (no tape) | — | 18.6 / 27.0 / 18.5 cm | — | NCC and OpenCV SGBM agree within 3 mm |

The tape starts at the camera front, while Z starts at the lens optical centre a few mm inside. With
f·B = 40.15 px·m, one pixel of disparity is about 0.9 cm at 0.6 m, 2.5 cm at 1 m and 10 cm at 2 m.

<img src="images/06_depth_map_three_boxes.jpg" alt="Depth map of three boxes (offline SGBM check)">

</details>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figures/bpu_dark.png">
  <img src="figures/bpu_light.png" alt="BPU latency: YOLOv8n 12.1 ms, YOLOv12n 27.6, YOLOv5s 33.2, YOLO11m 40.5, YOLOv10 52.2">
</picture>

<details>
<summary><b>Why YOLO11m, and early pipeline timings</b></summary>

YOLO11m scored a small white cup at 60 cm that YOLOv8n did not pick up. With two BPU threads the model-only throughput
is YOLOv8n 169 FPS, YOLOv12n 53, YOLOv5s 65, YOLO11m 31, YOLOv10 59 (`hrt_model_exec perf`, 200 frames). Change the
model with the node's `model` parameter.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figures/speedup_dark.png">
  <img src="figures/speedup_light.png" alt="Stage 1 speed-ups: YOLOv8n step 62.6 to 33 ms, stereo step 890 to 80 ms">
</picture>

</details>

