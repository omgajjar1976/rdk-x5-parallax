<div align="center">

# Parallax

**Stereo hardware-in-the-loop driving on the RDK X5: the board sees through a stereo camera pair, measures how far each object is, and drives the car**

![Board](https://img.shields.io/badge/board-RDK%20X5%204GB-2b2b2b)
![Camera](https://img.shields.io/badge/camera-GS130W%20stereo-2b2b2b)
![Model](https://img.shields.io/badge/BPU-YOLO11m-257de0)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%2F%20TROS%20%2B%20Jazzy-22314e)
![Simulator](https://img.shields.io/badge/simulator-Webots%20%2B%20SUMO-5b4b8a)
![License](https://img.shields.io/badge/license-Apache--2.0-blue)
![Challenge](https://img.shields.io/badge/Dream%20Keeper-Winter%202026-f47230)

[Dashboard](#live-dashboard) · [Demos](#demos) · [How it works](#how-it-works) · [Results](#results) · [Quick start](#quick-start) · [Real camera](#real-camera) · [Troubleshooting](#troubleshooting) · [Contributions](#contributions-to-d-robotics)

<img src="docs/media/gifs/pedestrian_stop.gif" width="720" alt="The simulated car stops for a pedestrian on a crossing; the lower-left window shows the boxes, distances and planner state from the RDK X5">

<sub>The RDK X5 stops the simulated car for a pedestrian. Left, top to bottom: simulator camera, simulator ground-truth depth, and the board's boxes, distances and planner state.</sub>

</div>

## What it does

A laptop simulates a road, a car, pedestrians, traffic and a stereo camera pair. The images go to a **real RDK X5** over
USB or Ethernet. On the board, every result runs through four ROS 2 nodes, and the speed command goes back to the simulated car.

- **Detects** road users with YOLO11m on the BPU.
- **Measures** a distance for every box from the stereo pair, with geometry only.
- **Decides** with a state machine: drive, slow down, stop and wait, or brake on a fault.
- **Protects** with a latched emergency stop and a command watchdog.
- **Is scored** against the simulator's true positions. The board never receives them.

The same perception node also runs on the real GS130W stereo camera.

## Live dashboard

<img src="docs/media/gifs/dashboard_board_drive.gif" width="960" alt="The Parallax dashboard during a drive run by the RDK X5: camera with detections and distances, lane view, timing charts and planner state">

<sub>One drive with the <b>RDK X5 in the loop</b> (4 December): the car drives, stops for the pedestrian, moves on and stops behind the parked car.
The car, cameras and road are simulated; perception and planning run on the board.
<a href="docs/media/videos/07_dashboard_board_drive.mp4">Full-resolution video</a> (31 s).</sub>

One window on the laptop shows what is happening at the same moment, so anyone can check the car's numbers against the simulator's truth:

| Part of the window | What it tells you |
|---|---|
| Six tiles | perception time, image-to-command delay, frame rate, simulation speed, car speed, gap ahead |
| What the car sees | every detection with its stereo distance, the true distance beside it, and the measured lane |
| Lane from above | measured lane against the true lane, with the error in centimetres |
| Distance vs truth | measured against true distance per object, and the error by range, including where it is large |
| Charts | board time per frame (model, stereo, total), delay and speed |
| Planner and safety | state and reason, speed sent to the car, nearest object, e-stop, steering |

Truth values are only displayed; the car never receives them. The dashboard only listens, so it adds no work on the board.
It comes in Python and C++ (Qt); see [how to run it](docs/dashboard.md).

<img src="docs/media/stills/parallax_dashboard.jpg" width="960" alt="Full frame of the dashboard while the car waits for a pedestrian">

## Demos

In every video the lower-left window shows what the **RDK X5 logged during that run** (boxes, stereo distances, planner
state), drawn over the simulator's camera view. The middle-left window is the simulator's ground-truth depth, used only
for scoring. Videos play in simulator time.

<table>
<tr>
<td width="50%"><img src="docs/media/gifs/waiting_pedestrian.gif" alt="A person waits beside the lane and the car approaches with care"></td>
<td width="50%"><img src="docs/media/gifs/random_traffic.gif" alt="Random traffic with a crossing pedestrian, a van and a parked car"></td>
</tr>
<tr>
<td align="center"><sub><b>Person waiting beside the lane</b></sub></td>
<td align="center"><sub><b>Random traffic scene</b></sub></td>
</tr>
<tr>
<td><img src="docs/media/gifs/lead_car.gif" alt="A lead car drives ahead and stops; the car stops behind it"></td>
<td><img src="docs/media/stills/dashboard_full.jpg" alt="Full view of one frame with the three windows"></td>
</tr>
<tr>
<td align="center"><sub><b>Lead car that stops</b></sub></td>
<td align="center"><sub><b>The full view</b></sub></td>
</tr>
</table>

| Full video | Shows |
|---|---|
| [Pedestrian crossing](docs/media/videos/01_pedestrian_crossing.mp4) | Stop for a crossing pedestrian, drive on, stop behind a parked car |
| [Emergency stop](docs/media/videos/02_emergency_stop.mp4) | E-stop pressed and reset. The safety node overrides the planner, so the window still shows the planner's own command |
| [Camera loss](docs/media/videos/03_camera_loss.mp4) | Images stop: the planner goes to FAULT and brakes, then recovers |
| [Lead car](docs/media/videos/04_lead_car.mp4) | A car ahead drives and stops |
| [Random traffic](docs/media/videos/05_random_traffic.mp4) | A random scenario with traffic |
| [Waiting pedestrian](docs/media/videos/06_waiting_pedestrian.mp4) | A person waits beside the lane, then walks on |

### Perception views

<table>
<tr>
<td width="50%"><img src="docs/media/stills/board_detections_traffic.jpg" alt="Board detections in traffic: bus, person and cars with distances"></td>
<td width="50%"><img src="docs/media/stills/board_detections_crossing.jpg" alt="Board detections at the crossing"></td>
</tr>
<tr>
<td align="center"><sub><b>Board detections with distance</b> in traffic</sub></td>
<td align="center"><sub><b>Board detections with distance</b> at the crossing</sub></td>
</tr>
<tr>
<td><img src="docs/media/stills/sim_camera_view.jpg" alt="Simulator left camera"></td>
<td><img src="docs/media/stills/sim_ground_truth_depth.jpg" alt="Simulator ground-truth depth"></td>
</tr>
<tr>
<td align="center"><sub><b>Simulator camera</b> sent to the board</sub></td>
<td align="center"><sub><b>Ground-truth depth</b> from the simulator, for scoring</sub></td>
</tr>
</table>

**Dense depth with StereoNet on the BPU** (evaluated on saved simulator frames; the driving loop uses per-box distance):

<img src="docs/media/stills/depth_comparison.jpg" alt="Left camera, ground-truth depth and StereoNet depth computed on the RDK X5">

### Simulator worlds

<table>
<tr>
<td width="50%"><img src="docs/images/09_sim_city.jpg" alt="City world with a crossing, pedestrians and traffic"></td>
<td width="50%"><img src="docs/images/10_sim_sf.jpg" alt="San Francisco world with traffic"></td>
</tr>
<tr>
<td align="center"><sub><b>City</b>: used for every driving scenario</sub></td>
<td align="center"><sub><b>San Francisco</b>: larger scene for camera and perception tests</sub></td>
</tr>
</table>

## How it works

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/hil_architecture_dark.svg">
  <img src="docs/figures/hil_architecture_light.svg" alt="Hardware-in-the-loop data flow between the laptop simulator and the RDK X5">
</picture>

| Part | Runs on | Job |
|---|---|---|
| `ros_bridge` | Laptop | Sends stereo, car speed and clock; applies speed commands; brakes if commands stop |
| `hil_input` | RDK X5 | Turns the simulator pair into the camera driver's image layout |
| `stereo_yolo` | RDK X5 | YOLO11m on the BPU, then a distance for every box |
| `planner` | RDK X5 | State machine: speed and braking |
| `safety` | RDK X5 | Latched emergency stop, command watchdog |
| Scorer | Laptop | Stopping gaps, collisions, braking and delay from the simulator's true positions |

### Distance from stereo

Inside the middle of each box, a 7x7 grid of 15x15 patches is matched (NCC) along the same row in the right image, with
a sub-pixel peak fit. The median disparity *d* gives **Z = f·B / d**, with f and B taken from `camera_info`.
`tools/build_native.sh` builds the C++ version of this step; without it the Python version runs.

### Driving logic

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/decision_flow_dark.svg">
  <img src="docs/figures/decision_flow_light.svg" alt="Planner and safety decision flow">
</picture>

| Safety behaviour | Rule |
|---|---|
| Emergency stop | Latched until an explicit reset |
| Missing data | No new result for 0.3 s, an image older than 0.5 s or a silent speedometer: brake |
| Pedestrians and cyclists | Watched across the whole camera view; the car stops early and waits |
| Someone waiting beside the lane | Approached gently and passed at walking pace |
| Gentle driving | Slowing is limited to 2.0 m/s²; speed rises faster on a free road |
| Hard-brake backstop | Acts at once when the current speed needs it |
| Command watchdog | The simulated car brakes if the board's commands stop |

Details: [architecture](docs/architecture.md).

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
Full method, raw outputs and scripts: **[benchmarks](docs/benchmarks.md)**.

| Measure, 30 November 2026 | Python | C++ |
|---|---|---|
| Stereo per frame on the board, 89 simulator frames, median (alone) | 32.7 ms on 8 threads | **2.2 ms on 1 thread** |
| Perception node per frame, driving | 87 ms | **50 ms** |
| Results per second, driving | 9.9 | **13.6** |
| Image-to-command delay, 95th percentile, simulator time | 190 ms | **120 ms** |
| Same, real time | 233 ms | **135 ms** |

Driving figures: 5 drives with Python and 3 with C++ of the same scripted scene; the longer scored run is still to come.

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
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/accuracy_dark.png">
  <img src="docs/figures/accuracy_light.png" alt="Stereo distance vs tape measure: box 60.9 cm, cup 60.4 cm, bottle 59-62 cm at 60 cm true; transparent bottle 30.0-31.5 cm at 30 cm true">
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

<img src="docs/images/06_depth_map_three_boxes.jpg" alt="Depth map of three boxes (offline SGBM check)">

</details>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/bpu_dark.png">
  <img src="docs/figures/bpu_light.png" alt="BPU latency: YOLOv8n 12.1 ms, YOLOv12n 27.6, YOLOv5s 33.2, YOLO11m 40.5, YOLOv10 52.2">
</picture>

<details>
<summary><b>Why YOLO11m, and early pipeline timings</b></summary>

YOLO11m scored a small white cup at 60 cm that YOLOv8n did not pick up. With two BPU threads the model-only throughput
is YOLOv8n 169 FPS, YOLOv12n 53, YOLOv5s 65, YOLO11m 31, YOLOv10 59 (`hrt_model_exec perf`, 200 frames). Change the
model with the node's `model` parameter.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/speedup_dark.png">
  <img src="docs/figures/speedup_light.png" alt="Stage 1 speed-ups: YOLOv8n step 62.6 to 33 ms, stereo step 890 to 80 ms">
</picture>

</details>

## Hardware

<table>
<tr>
<td width="50%"><img src="docs/media/stills/hardware_setup.jpg" alt="RDK X5 with the stereo camera on its stand, connected to the laptop"></td>
<td width="50%"><img src="docs/images/08_mount_top.jpg" alt="Stand from above: board behind the camera"></td>
</tr>
<tr>
<td align="center"><sub><b>Test bench</b>: RDK X5 and camera, USB link to the laptop</sub></td>
<td align="center"><sub><b>3D-printed stand</b> with a tilt pivot</sub></td>
</tr>
</table>

| Item | Detail |
|---|---|
| Board | RDK X5, 4 GB, RDK OS 3.5.0, TogetheROS (ROS 2 Humble) |
| Camera | RDK Stereo Camera GS130W: 2x SC132GS global shutter, 80 mm baseline |
| Laptop | Ubuntu 24.04, ROS 2 Jazzy, Webots R2025a, SUMO 1.18 |

## Quick start

Pick the path that matches what you have.

| Path | You need | You get |
|---|---|---|
| [A. Simulator only](#a-simulator-only-no-board-needed) | A Linux PC | The full driving stack, with a stand-in for the board's detector |
| [B. Board in the loop](#b-board-in-the-loop) | PC + RDK X5 + USB cable | The RDK X5 driving the simulated car |
| [C. Real camera](#real-camera) | RDK X5 + GS130W | Live detections with distance in your browser |

### What you need

| Software | Version used here | Needed for | Notes |
|---|---|---|---|
| Ubuntu | 24.04 | A, B | |
| ROS 2 Jazzy | `ros-jazzy-ros-base` or desktop | A, B | with `ros-jazzy-ackermann-msgs` and `ros-jazzy-rmw-cyclonedds-cpp` |
| colcon | `python3-colcon-common-extensions` | A, B | builds the `ai_msgs` message types |
| Webots | R2025a | A, B | about 0.5 GB installed; downloads 3D models on first start |
| SUMO | 1.18.0 (`sumo`, `sumo-tools`) | A, B | traffic |
| Python | 3.12 | A, B | `python3-venv` for path A |
| Ultralytics + PyTorch | 8.4.220 + 2.15.0 | A | the largest item: allow about 6 GB for this Python environment |
| D-Robotics `x5-hobot-sp-samples` | current `main` | A | helper code used by the perception node |
| Xvfb | `xvfb` | optional | run without a window (`sim/scenarios/hidden.sh`) |
| ffmpeg | 6.1 | optional | only to convert recorded videos |
| RDK X5 + RDK OS | 3.5.0 (TROS Humble) | B, C | plus `ros-humble-ackermann-msgs`, `ros-humble-rmw-cyclonedds-cpp` for B |
| GS130W stereo camera | | C | |

An NVIDIA GPU is optional. It is used when present.

### Set up the PC (paths A and B)

Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and
[Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a), then:

```bash
sudo apt install sumo sumo-tools xvfb python3-venv python3-colcon-common-extensions \
                 ros-jazzy-ackermann-msgs ros-jazzy-rmw-cyclonedds-cpp
git clone https://github.com/omgajjar1976/rdk-x5-parallax && cd rdk-x5-parallax
```

The worlds are included in `sim/worlds/`. The first start downloads the 3D models they use, so keep the internet on.

### A. Simulator only (no board needed)

The stand-in runs the same ROS 2 nodes on the PC. Only the detector is replaced (Ultralytics YOLO11m), and the board's
recorded result timing is emulated. It is for development: its numbers are not board results.

```bash
# 1. Python with ROS access and the detector
python3 -m venv --system-site-packages ~/parallax-venv
~/parallax-venv/bin/pip install ultralytics
export STANDIN_PYTHON=~/parallax-venv/bin/python

# 2. optional but recommended: the C++ stereo step (needs g++)
tools/build_native.sh

# 3. the board's message types
(cd sim/standin/ros_ws && source /opt/ros/jazzy/setup.bash && colcon build)

# 4. D-Robotics helper code used by the perception node
git clone --depth 1 https://github.com/D-Robotics/x5-hobot-sp-samples ~/x5-hobot-sp-samples
export PYDEV_DEMO=~/x5-hobot-sp-samples/debian/app/pydev_demo

# 5. drive
TARGET=laptop sim/scenarios/drive_test.sh 150 city
```

A Webots window opens, the car drives, stops for the pedestrian, drives on and stops behind the parked car. The run ends
by itself and prints a score:

```text
== score (true positions)
  STOP at sim ...: gap ... m to HIL_PED_B
  STOP at sim ...: gap ... m to WEBOTS_VEHICLE1
  collisions while moving: 0
```

To run without any window, put `sim/scenarios/hidden.sh` in front of the command.

### B. Board in the loop

**Once, on the board** (RDK OS 3.5.0):

```bash
sudo apt install ros-humble-ackermann-msgs ros-humble-rmw-cyclonedds-cpp
```

The perception node uses the sample helpers under `/app/pydev_demo` (package `hobot-sp-samples`) and the YOLO11m model
`yolo11m_detect_bayese_640x640_nv12_modified.bin`, which the `hobot-models-basic` package (1.2.0 here) installs in
`/opt/hobot/model/x5/basic/`. Set the node's `model` parameter if your path differs.

**USB network.** Connect the board's USB-C *device* port to the PC. The board appears at `192.168.128.10`; give the PC
`192.168.128.100/24` on the new network interface. Power the board from its own 5 V / 5 A supply. If your board names the
USB interface differently from `usb1`, edit `config/cyclonedds_board_usb.xml`.

**SSH name.** Add a host called `rdk` to `~/.ssh/config`, pointing to the board, with key login.

**Wired Ethernet (faster, recommended).** A standard cable between the PC and the board carries the images about four
times faster than USB. The board's wired address is `192.168.127.10`; give the PC `192.168.127.100/24`. Frames of
0.7 MB arriving at gigabit speed need a larger receive buffer on the board, set once:

```bash
echo "net.core.rmem_max=33554432" | sudo tee /etc/sysctl.d/90-parallax-dds.conf
sudo sysctl -p /etc/sysctl.d/90-parallax-dds.conf
```

`config/cyclonedds_board_eth.xml` then asks CycloneDDS for a 10 MB buffer
([ROS 2 DDS tuning](https://docs.ros.org/en/jazzy/How-To-Guides/DDS-tuning.html)). Point the SSH name at the wired
address and add `LINK=eth` to the drive command.

**Copy the code to the board** and drive:

```bash
./deploy.sh rdk                              # copies the board code to ~/parallax and builds the C++ step there
sim/scenarios/drive_test.sh 150 city         # over USB; TARGET=board is the default
LINK=eth sim/scenarios/drive_test.sh 150 city   # over the Ethernet cable
```

Use `BOARD_HOST`, `BOARD_IP` and `BOARD_DIR` if your names differ.

### Run the test scenarios

Add `TARGET=laptop` for the stand-in; leave it out for the board.

| Command | What it does |
|---|---|
| `sim/scenarios/drive_test.sh 150 city` | One crossing + parked-car drive |
| `SCENARIO=empty sim/scenarios/drive_test.sh 150 city` | Empty road |
| `SCENARIO=lead LEAD_KMH=10 sim/scenarios/drive_test.sh 150 city` | A car ahead drives and stops |
| `ESTOP=7,11 CROSS=-1000 sim/scenarios/drive_test.sh 150 city` | Emergency stop at 7 s, reset at 11 s |
| `HIL_BLANK_CAM=7,10 CROSS=-1000 sim/scenarios/drive_test.sh 150 city` | Camera loss from 7 s to 10 s |
| `sim/scenarios/fsm_live.sh my_run` | The whole scripted set with reports |
| `sim/scenarios/random_batch.py my_run --seeds 1-30` | Repeatable random scenarios, each judged from true positions |
| `python3 tools/overlay_video.py movie.mp4 run_dir out.mp4` | Add the perception window to a recorded drive |

Record a drive with `HIL_MOVIE=/absolute/path.mp4`. Logs and scores go to `sim/data/`. Both `fsm_live.sh` and
`random_batch.py` default to the stand-in.

Unit tests (ROS 2 Jazzy sourced, `ai_msgs` built, `PYDEV_DEMO` set as above):

```bash
source sim/standin/ros_ws/install/setup.bash
for t in tests/test_*.py; do python3 $t; done
```

## Real camera

On the board, with the GS130W connected:

```bash
git clone https://github.com/omgajjar1976/rdk-x5-parallax ~/parallax
source /opt/tros/humble/setup.bash
ros2 launch ~/parallax/launch/stereo_yolo.launch.py
```

Open **`http://<board-ip>:8000`** and click the web display. The node prints a summary every 30 frames:

```text
5.8 fps | yolo 71.7 ms, stereo 84.2 ms, total 156.1 ms, frame age 227 ms | bottle 0.30m
```

`tools/real_capture.py <label>` saves frames with their detections for tape-measure tests.

<table>
<tr>
<td width="50%"><img src="docs/images/00_setup_bottle_one_tile.jpg" alt="RDK X5 and GS130W on the stand, bottle one floor tile ahead"></td>
<td width="50%"><img src="docs/images/04_ai_bottle_30cm.jpg" alt="Browser view served by the board: bottle detected at 0.32 m"></td>
</tr>
<tr>
<td align="center"><sub><b>The rig</b>: bottle one floor tile (60 cm) ahead</sub></td>
<td align="center"><sub><b>The output</b>: served by the board, <code>bottle 0.32m</code> for a bottle at 30 cm</sub></td>
</tr>
</table>

<details>
<summary><b>Full board setup: flashing, camera cable, dependencies</b></summary>

1. **Flash** the RDK OS 3.5.0 server image (`rdk-x5-ubuntu22-preinstalled-server-3.5.0-arm64.img.xz`,
   md5 `ec3aac7fff7ccd807d1e23a04edd115b`) with balenaEtcher or `dd`. Check the md5 first.
2. **Boot and log in** with the default account from the RDK documentation, and change the password. The first boot grows
   the root partition to the full card.
3. **Camera cable, board powered off.** GS130W rule (from the accessory documents):
   - camera end: contacts face **away from** the camera PCB;
   - board end: contacts face **toward the Ethernet port**.

   The GS130W**i** is the opposite. Check that both sensors answer:
   ```bash
   sudo i2cdetect -y -r 6 0x30 0x33
   sudo i2cdetect -y -r 4 0x30 0x33
   ```
4. **Dependencies** come with the stock image: `tros-humble` (`mipi_cam`, `hobot_codec`, `websocket`, `hobot_shm`,
   `ai_msgs`), `hbm_runtime`, OpenCV, NumPy and `hobot-sp-samples`.

<img src="docs/images/07_mount_front.jpg" width="420" alt="Stand, front: both lenses">

</details>

<details>
<summary><b>Calibration read from the GS130W EEPROM</b></summary>

| Quantity | Left | Right |
|---|---|---|
| Raw fx / fy (1280x1088) | 665.01 / 664.88 | 664.76 / 665.03 |
| Raw cx / cy | 640.96 / 542.24 | 638.15 / 542.65 |
| Translation R→L | (-80.019, 0.106, 0.137) mm, baseline **80.02 mm** | |
| Rectified (rotation 90) | f 501.797 px, cx 640.748, cy 542.520 | P[3] = -40153.5 px·mm |
| Row alignment after rectification | 83 % of 161 textured patches within ±1 px vertically | |

<img src="docs/images/05_rectified_pair_left_right.jpg" alt="Rectified left and right pair">

</details>

## Troubleshooting

<details>
<summary><b>Camera not detected: <code>i2c_designware ... controller timed out</code></b></summary>

Check the cable orientation. Power off and seat it using the GS130W rule (camera end away from the PCB, board end toward
Ethernet), then run the `i2cdetect` commands above.
</details>

<details>
<summary><b>Left/right shifted vertically, preview sideways, <code>camera_info</code> looks rotated</b></summary>

The camera's EEPROM stores a calibration angle of 90°. The driver turns the output by `mipi_rotation − 90`, and the
default is 0, so the output is turned 270°. Launch with `mipi_rotation:=90.0`; the launch file in this repository does.
</details>

<details>
<summary><b><code>There are no available host</code> or <code>create_and_run_vflow ... failed, ret -217</code></b></summary>

Another `mipi_cam` process still owns the camera. Run `pkill -f "[m]ipi_cam"`, then launch again.
</details>

<details>
<summary><b>Boxes are wrong with the sample YOLOv8 helpers</b></summary>

The sample helper skips `SCALE` quantized outputs. This repository decodes them per channel in
`stereo_geom.decode_yolov8_level` ([pull request 21](https://github.com/D-Robotics/x5-hobot-sp-samples/pull/21)).
</details>

<details>
<summary><b>The simulator does not start</b></summary>

| Message | What to do |
|---|---|
| `set STANDIN_PYTHON to a Python that has ultralytics` | Export `STANDIN_PYTHON` as in path A |
| `world not built for ros_bridge` | Run `python3 sim/make_world.py` |
| `leftover webots or nodes are still running` | Close Webots and stop the old nodes |
| `board not reachable at ...` | Check the USB network, or set `BOARD_IP` |
| Models missing on first start | Keep the internet connected; Webots downloads them once |

</details>

<details>
<summary><b>Small tips</b></summary>

| Symptom | Tip |
|---|---|
| `pkill -f name` ends your own SSH command | Use `pkill -f "[n]ame"` |
| `rdkos_info` prints `Permission denied` | `sudo rdkos_info` |
| Few stereo matches on transparent or plain objects | Prefer textured, matte objects for tape tests |

</details>

## Repository layout

| Folder | Contents |
|---|---|
| `src/` | Board nodes: perception, planner, safety, simulator input |
| `launch/`, `config/` | Launch files and network settings |
| `sim/` | World generator, worlds, controllers, scenarios and scoring, laptop stand-in |
| `tests/` | Unit and recorded-input tests |
| `benchmarks/` | Benchmark scripts, sample data and raw results ([report](docs/benchmarks.md)) |
| `tools/` | Camera recorder, video overlay, figure generator |
| `docs/` | Diagrams, photos, demo media, design documents |

## Scope

- The driving system controls **speed and braking** on a **straight road**. The car, cameras and traffic used for driving
  are simulated; the computer making the decisions is a real RDK X5.
- The real stereo camera is used for perception and tape-measure checks, measured so far up to 60 cm in the table above.
- These are research and simulator tests, not a safety certification for a real vehicle.

**Next stage:** keeping a 2.0 s gap behind a lead car, steering for curved roads, StereoNet in the live loop, and longer
real-camera distance tests. See the [roadmap](ROADMAP.md).

## Contributions to D-Robotics

Work from this project sent back to the D-Robotics community:

| Contribution | Topic |
|---|---|
| [x5-hobot-sp-samples pull request 21](https://github.com/D-Robotics/x5-hobot-sp-samples/pull/21) | Dequantize `SCALE` outputs in the sample helpers |
| [x5-hobot-sp-samples pull request 22](https://github.com/D-Robotics/x5-hobot-sp-samples/pull/22) | Use `--nms-thres` for the NMS IoU threshold |
| [accessories_doc pull request 6](https://github.com/D-Robotics/accessories_doc/pull/6) | GS130W quick start: when to use `mipi_rotation:=90.0` |
| [hobot_mipi_cam issue 115](https://github.com/D-Robotics/hobot_mipi_cam/issues/115) | GS130W default rotation and stereo alignment |
| [hobot_mipi_cam issue 117](https://github.com/D-Robotics/hobot_mipi_cam/issues/117) | Clearer message when the camera is already in use |

More notes with measurements: [UPSTREAM_ISSUES.md](UPSTREAM_ISSUES.md).

## Documents

| Document | Contents |
|---|---|
| [Benchmarks](docs/benchmarks.md) | Every speed and accuracy measurement on the board, with raw outputs |
| [Architecture](docs/architecture.md) | Data flow, modules and their safety behaviour, ROS 2 graph |
| [Proposal](docs/stage2/PROPOSAL.md) | The Stage 2 proposal as submitted: problem, users and targets |
| [Engineering plan](docs/stage2/ENGINEERING_PLAN.md) | The Stage 2 plan: parts and risks |
| [Dashboard](docs/dashboard.md) | One window with camera, detections, lane, depth, timing, planner and simulator truth |
| [Roadmap](ROADMAP.md) | What is done and what comes next |

### Stage 1 evidence

| Item | Evidence |
|---|---|
| Flash and SSH: OS 3.5.0, hardware model, BPU status | [01_flash_ssh_rdkos_info.png](docs/images/01_flash_ssh_rdkos_info.png) |
| Sensor on MIPI: `sc132gs-1280p init success`, about 60 fps; internet ping | [02_camera_init_rate_internet.png](docs/images/02_camera_init_rate_internet.png) |
| Stereo preview served by the board | [03_stereo_preview_on_board.jpg](docs/images/03_stereo_preview_on_board.jpg) |
| Detection with distance on the board | [04_ai_bottle_30cm.jpg](docs/images/04_ai_bottle_30cm.jpg) |

## License and credits

Apache-2.0, see [LICENSE](LICENSE) and [NOTICE](NOTICE). Simulator world credits are in
[sim/worlds/README.md](sim/worlds/README.md).
