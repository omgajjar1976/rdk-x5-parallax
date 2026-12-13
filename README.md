<div align="center">

![Board](https://img.shields.io/badge/board-RDK%20X5%204GB-f47230)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%2F%20TROS-22314e)
![Language](https://img.shields.io/badge/C%2B%2B-composable%20nodes-00599c)
![Model](https://img.shields.io/badge/BPU-YOLO11m%20%2B%20LaneLines-257de0)
![Simulator](https://img.shields.io/badge/simulator-Webots%20%2B%20SUMO-5b4b8a)
![License](https://img.shields.io/badge/license-Apache--2.0-blue)

[**Demo video (5 min)**](https://github.com/omgajjar1976/rdk-x5-parallax/releases/download/v1.0/parallax_demo.mp4) · [**How it works**](#how-it-works) · [**What it can do**](#what-it-can-do) · [**Problems solved**](#problems-found-by-driving-and-solved) · [**Results**](#results) · [**Run it**](#run-it) · [**For D-Robotics users**](#for-rdk-users)

# Parallax

### A self-driving car in simulation. Its brain is a real [D-Robotics RDK X5](https://developer.d-robotics.cc/en/rdkx5).

**Give it a destination: it plans the route, reads the signals, turns, replans around a blocked road and stops for people.**

Closed-loop, hardware-in-the-loop autonomous driving on one edge computer: INT8 perception on the BPU; stereo depth, sensor fusion,
global routing, behaviour planning and control on the CPU.

<img src="docs/media/gifs/town_highlights.gif" width="100%" alt="The car turning left on the arrow, stopping for a person, turning right and following a slower car">

<sub>Four of the abilities, from drives the board made: replayed in the simulator, drawn with what the RDK X5 logged, shown at 2x. <a href="docs/media/videos/town_highlights.mp4">Full 80 s highlight video</a></sub>

| **21 / 21** | **106 ms** | **13 / s** | **0.59 ms** |
|:---:|:---:|:---:|:---:|
| town scenarios passed<br>with the board in the loop | camera image to<br>driving command (median) | YOLO11m + lane network<br>together on the BPU (10 when lamps need a second look) | our lane network<br>per frame on the BPU |

</div>

---

## What it can do

<table>
<tr>
<td width="50%" valign="top"><img src="docs/media/stills/town_red_light.jpg" alt="The car stopping at a red light"><br><b>🚦 Reads signals</b><br>Lamps and left-turn arrow from the camera, with a signal timetable. Stops at the line, leaves on green.</td>
<td width="50%" valign="top"><img src="docs/media/stills/town_person_stop.jpg" alt="The car stopped for a person on a crossing, with the distance the board measured: 10.9 m"><br><b>🚶 Stops for people</b><br>YOLO11m on the BPU, a stereo distance for every box (here 10.9 m), and a front LiDAR guard.</td>
</tr>
</table>

| | Ability |
|---|---|
| 🗺️ | **Routes to a destination** on a lane map, counting the wait at each signal |
| 🔁 | **Replans** for a blocked road or a new destination while driving |
| 🛣️ | **Keeps its lane** with its own network, and holds it from the map if the camera goes blind |
| ↩️ | **Turns** left on the arrow and right, and **follows** slower cars |
| ↔️ | **Changes lanes** before a turn (in simulation): a side LiDAR checks the next lane, and the car waits until it is free |
| 👁️ | **Sees traffic:** boxes and stereo distances from YOLO11m on the BPU |
| 🚕 | **Takes rides back to back**, like a small robotaxi |
| 🛑 | **Fails safe:** latched emergency stop, command watchdog, stop on missing camera, speed or LiDAR |

The town, traffic and signal timetable are simulated. Perception, planning and control run on the RDK X5.

### Four rides, one after another

<table>
<tr>
<td width="55%"><img src="docs/media/stills/town_taxi_rides.jpg" alt="Top view of the simulated town with four rides drawn from the start to destinations 1 to 4"></td>
<td width="45%" valign="top">

A top view of the town with one drive on the board drawn on it: from **S**, four destinations in turn.

| Ride | Arrived after |
|---|---|
| 🟧 1 | 129 s |
| 🟦 2 | 256 s |
| 🟩 3 | 357 s |
| 🟪 4 | 576 s |

Each next destination is sent only after the car reports it has arrived.

</td>
</tr>
</table>

## How it works

```mermaid
flowchart LR
    subgraph PC["Laptop: the world"]
        SIM["Webots + SUMO<br/>town, traffic, signals"]
        SCORE["Scorer<br/>ground truth"]
    end
    subgraph X5["RDK X5: the car's computer"]
        IN["input"] --> PER["perception<br/>YOLO11m + LaneLines on BPU<br/>stereo distance, lamps"]
        PER --> PLAN["planner<br/>route, junctions, speed, steering"]
        PLAN --> SAFE["safety<br/>e-stop, watchdog"]
    end
    SIM -- "stereo images, LiDAR, speed" --> IN
    SAFE -- "speed + steering" --> SIM
    SIM -. "true positions (never sent to the car)" .-> SCORE
```

## Problems found by driving, and solved

Driving on the real board, and scoring every run against the truth, is what exposed these.

### The lane model that looked perfect and was not

<img src="docs/media/stills/lane_before_after.png" width="100%" alt="Lane mask from the quantised off-the-shelf model, broken, beside the new network, clean">

The INT8 build of an off-the-shelf lane model matched at **0.998 similarity** but scored **0.23 lane IoU** against the float model.
I taught a small plain network (375k parameters) from the float model's output: **0.96 IoU, 0.59 ms** on the BPU, tested on simulator
roads. [Benchmark](benchmarks/lane_own_network_2026-12-07.md) · [How to build it](tools/lane_model/README.md)

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/lane_iou_dark.png">
  <img src="docs/figures/lane_iou_light.png" width="100%" alt="Line IoU on the BPU: off-the-shelf model variants 0.21 to 0.69, our LaneLines network 0.96 at 0.59 ms">
</picture>

| Lane finder on a held-out route | Lane found | Centre error at 10 m (median) |
|---|---|---|
| Paint finder | 264 / 271 | 332 mm |
| TwinLiteNet, float, 320x176 (laptop) | 132 / 271 | 19 mm |
| **LaneLines (ours)** | **268 / 271** | **13 mm** |

### Four more

| What went wrong on the road | Fix |
|---|---|
| After a left turn, the old road's lane memory steered the car off the new road | The memory is cleared when a crossing completes |
| Starting a turn, the car braked for a vehicle waiting in the next lane | "In our path" is judged against the turn path, not a parabola fitted to it |
| As the car squatted on its springs, the LiDAR saw the road as an obstacle | Flat, low clusters are treated as road |
| A lit green arrow rendered almost white, and read as nothing | The lit lamp is also read by its position in the head |

## Results

**Parallax Town, car running on the RDK X5** (12 December 2026). Every run is scored from the simulator's truth: collisions, wrong side,
straddling lanes, stop gap, signal legality and distance to the destination.
[Charts and records](docs/benchmarks.md)

| Group | Scenarios (all passed) |
|---|---|
| Lane and safety | lane hold · camera blackout · sudden obstacle · emergency stop · slow and faster lead car · following gap |
| Junctions | signalled junction · right turn · left turn on the arrow · person at a crossing · lane change · lane change after waiting |
| Routes | three left turns · mixed route · right turns · four junctions · blocked road · new destination · four taxi rides · rides asked on the map |

| Image to command | median | 95th percentile |
|---|---|---|
| Moving | 106 ms | 152 ms |
| Standing | 134 ms | 205 ms |

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/drive_timeline_dark.png">
  <img src="docs/figures/drive_timeline_light.png" width="100%" alt="Speed over one drive with the signal state the board saw under it">
</picture>

### Speed

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/latency_hist_dark.png">
  <img src="docs/figures/latency_hist_light.png" width="100%" alt="Histogram of image-to-command delay while driving: median 106 ms, 95th percentile 152 ms">
</picture>

| Stereo distance per frame on the board | Python | C++ |
|---|---|---|
| Time, median over 89 simulator frames | 32.7 ms on 8 threads | **2.2 ms on 1 thread** |

### Real camera

The car's perception runs on the GS130W stereo camera: **7.6 results/s** with YOLO11m on the BPU, checked against a tape measure.

<img src="docs/media/stills/real_camera_rig.jpg" width="49%" alt="RDK X5, stereo camera and tape measure on a rooftop"> <img src="docs/media/stills/real_camera_live.jpg" width="49%" alt="Live view from the board measuring a bin at 2.4 m">

| Tape | 0.6 m | 1.2 m | 1.8 m | 2.4 m |
|---|---|---|---|---|
| Camera | 0.633 m | 1.278 m | 1.911 m | 2.618 m |

[Details](docs/benchmarks.md#real-camera-against-a-tape-measure)

<img src="docs/media/gifs/dashboard_board_drive.gif" width="100%" alt="Live dashboard during a drive: detections with distance, lane view, timing and planner state">

<sub>The live dashboard shows what the board sees and decides next to the simulator's truth.</sub> [More demos and results](docs/results.md)

## Run it

```bash
git clone https://github.com/omgajjar1976/rdk-x5-parallax && cd rdk-x5-parallax
python3 sim/make_town.py                                      # build the town
python3 sim/scenarios/town_suite.py                           # drive every scenario on the laptop
HIL_SIGNALS=short python3 sim/scenarios/town_suite.py         # the same with a 42 s signal cycle instead of 56 s: less waiting
TARGET=board LINK=eth python3 sim/scenarios/town_suite.py     # the same, with the car on the RDK X5
```

Set the machine up first: **[setup, quick start and troubleshooting](docs/setup.md)**. The lane network's board file is built with
[`tools/lane_model`](tools/lane_model/README.md).

## For RDK users

Things from this project you can reuse on your own RDK X5:

| Reuse | Where |
|---|---|
| Hardware-in-the-loop bench: simulator on a PC, your nodes on the board | [`sim/`](sim), [`deploy.sh`](deploy.sh) |
| Scenario suite that scores drives against ground truth | [`sim/scenarios/town_suite.py`](sim/scenarios/town_suite.py) |
| Check a quantised lane model on the output that matters | [`tools/lane_model/check_quantized.py`](tools/lane_model/check_quantized.py) |
| Stereo distance per box in C++ (2.2 ms per frame, one thread) | [`src/native/`](src/native), [benchmarks](docs/benchmarks.md) |
| Live dashboard | [`docs/dashboard.md`](docs/dashboard.md) |

**Sent back to D-Robotics:**

- [samples PR 21](https://github.com/D-Robotics/x5-hobot-sp-samples/pull/21): samples left `SCALE` outputs as raw integers, giving wrong YOLOv8 boxes; dequantises them.
- [samples PR 22](https://github.com/D-Robotics/x5-hobot-sp-samples/pull/22): five samples used the score threshold as the NMS threshold; `--nms-thres` now works.
- [accessories_doc PR 6](https://github.com/D-Robotics/accessories_doc/pull/6): GS130W quick start now says when to set `mipi_rotation:=90.0`.
- [mipi_cam issue 115](https://github.com/D-Robotics/hobot_mipi_cam/issues/115): default rotation shifts the left and right images vertically, so stereo matching fails.
- [mipi_cam issue 117](https://github.com/D-Robotics/hobot_mipi_cam/issues/117): a second camera launch fails without saying the camera is already in use.
- [stereonet issue 51](https://github.com/D-Robotics/hobot_stereonet/issues/51): shutdown runs a shell command built from an already destroyed string.

## Inside the repository

| Folder | Contents |
|---|---|
| `cpp/` | The car code in C++, as composable nodes ([layout and build](cpp/README.md)) |
| `src/` | The Python reference of the same nodes ([architecture](docs/architecture.md)) |
| `sim/` | Town generator, worlds, controllers, scenarios and scoring |
| `tests/`, `benchmarks/` | Tests (Python and C++ agree), measurement records |
| `docs/` | [Setup](docs/setup.md) · [Stage 2 measures](docs/stage2_results.md) · [Architecture](docs/architecture.md) · [Interfaces](docs/interfaces.md) · [Scope and safety](docs/safety.md) · [Calibration](docs/calibration.md) · [Limits and recovery](docs/known_issues.md) · [Routes and signals](docs/town_routes_and_signals.md) · [Benchmarks](docs/benchmarks.md) |

## License and credits

Apache-2.0, see [LICENSE](LICENSE) and [NOTICE](NOTICE). The lane network was taught by
[TwinLiteNet](https://github.com/chequanghuy/TwinLiteNet). Simulator world credits are in [sim/worlds/README.md](sim/worlds/README.md).
