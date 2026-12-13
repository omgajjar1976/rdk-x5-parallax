# Setup, quick start and troubleshooting

[Back to the project](../README.md)

## Hardware

<table>
<tr>
<td width="50%"><img src="media/stills/hardware_setup.jpg" alt="RDK X5 with the stereo camera on its stand, connected to the laptop"></td>
<td width="50%"><img src="images/08_mount_top.jpg" alt="Stand from above: board behind the camera"></td>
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
~/parallax-venv/bin/pip install -r sim/standin/requirements.txt   # pinned versions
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

### Build, launch, stop and recover

| Step | Command (on the PC unless it says board) |
|---|---|
| Clone | `git clone https://github.com/omgajjar1976/rdk-x5-parallax && cd rdk-x5-parallax` |
| Build on the board | `CPP=1 ./deploy.sh rdk` |
| Launch a drive | `cd sim && TARGET=board LINK=eth python3 scenarios/town_suite.py route_lefts` |
| Launch the car's nodes alone (board) | `source /opt/tros/humble/setup.bash && source ~/parallax/cpp_build/env.sh && ros2 launch ~/parallax/cpp/launch/hil.launch.py drive:=true steer:=true` |
| Emergency stop (any ROS 2 shell on the car's network) | `export ROS_DOMAIN_ID=7 && ros2 topic pub --once /hil/estop std_msgs/msg/Bool "{data: true}"` |
| Release the stop | `ros2 topic pub --once /hil/estop_reset std_msgs/msg/Empty "{}"` |
| Stop the nodes (board) | `Ctrl+C`, or `pkill -INT -f hil.launch.py` |
| Safe power off (board) | `sudo poweroff`, then unplug |
| After an unclean power off | run `tools/board_recovery/status.sh` on the board; see [limits and recovery](known_issues.md) |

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
<td width="50%"><img src="images/00_setup_bottle_one_tile.jpg" alt="RDK X5 and GS130W on the stand, bottle one floor tile ahead"></td>
<td width="50%"><img src="images/04_ai_bottle_30cm.jpg" alt="Browser view served by the board: bottle detected at 0.32 m"></td>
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

<img src="images/07_mount_front.jpg" width="420" alt="Stand, front: both lenses">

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

<img src="images/05_rectified_pair_left_right.jpg" alt="Rectified left and right pair">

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

