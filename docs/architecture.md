# Parallax: architecture

## Data flow

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figures/hil_architecture_dark.svg">
  <img src="figures/hil_architecture_light.svg" alt="Laptop: Webots+SUMO -> ros_bridge -> stereo pair to RDK X5 hil_input -> stereo_yolo (YOLO11m BPU) and StereoNet (BPU) -> planner+safety -> cmd_drive back to ros_bridge; ground truth only to the laptop scorer">
</picture>

Sensors (simulated stereo, or the real GS130W) → neural networks on the BPU (YOLO11m; StereoNet is next stage) → decision on the CPU
(planner + safety) → actuator (simulated car via Ackermann commands). Ground truth never reaches the board.

## Modules

| Module | Where | Inputs | Outputs | Failure modes → handling |
|---|---|---|---|---|
| Webots + SUMO world | Laptop | world file, SUMO routes | rendered stereo, physics | Real-time factor drops (measured 0.81–0.95 with ~60 cars) → `/clock` is published, the board uses sim time for latency |
| `ros_bridge` | Laptop, in the ego controller | Webots cameras, RangeFinder, `/hil/cmd_drive` | stereo images + camera_info, `/clock`, ground truth | No command for 0.5 s → full brake (tested); speed ≤ 30 km/h, steer ≤ 0.5 rad clamps |
| `hil_input` | RDK X5 | `/hil/stereo/*/image_raw` bgr8 | NV12 stereo in the same layout as `mipi_cam` (`/image_combine_raw`) | Left/right stamps differ → drop the pair; > 200 ms old → drop and count |
| `stereo_yolo` (Stage 1, built) | RDK X5 | NV12 stereo, rectified `camera_info` | `/stereo_yolo/detections` (class, box, distance) | < 5 textured patches → distance NaN (planner handles it, see below); model load fail → node exits, safety brakes |
| StereoNet (`hobot_stereonet`) | RDK X5 BPU | stereo pair | dense depth image | Unverified ROS-topic input (risk 3) → fallback: per-box stereo only |
| `planner` | RDK X5 CPU | detections, depth, own speed | `/hil/cmd_drive` | No new perception result for 0.3 s, or its image older than 0.5 s → brake; object in lane with NaN distance → never ignored (see below); speed command clamped |
| `safety` | RDK X5 CPU | `/hil/estop`, planner output | gated `/hil/cmd_drive` | E-stop latched until reset; heartbeat to the bridge, whose watchdog brakes if the board dies |
| Scorer (`check_depth.py`, scenario scoring) | Laptop | ground-truth depth/odom, board depth, detections | report + plots | Stamp mismatch → refuses to score ("copy header.stamp") |

**Object in the ego lane with no valid distance** (planner), in this order:

1. If it had a valid distance in the last 0.3 s, predict from that distance and closing speed.
2. Otherwise estimate from the box height, assuming the smallest plausible height for its class, so the error is on the near side.
3. If neither is possible, brake.

**People and cyclists are watched across the whole camera view.** One moving towards the lane fast enough to get there
before the car does (position from the image column, over at least 0.3 s) is treated as already in the lane. One standing
or walking away beside the lane is not, so a person on the pavement cannot stall the car. Someone who has crossed and
left the lane is cleared even while still in view; they count again after coming 1.0 m back, or once in the lane. The gap is reduced by the
distance driven since the image was taken, measured with the car's speedometer (the commanded speed is not the car's
speed while it is pulling away or braking). Straight road only: there is no correction for the car turning yet.

**Road-contact distance (simulator only so far):** with `cam_height_m` set, a vehicle whose box bottom is visible gets a second
distance `Z = fy * height / (box_bottom_row - horizon_row)`, and the planner uses the **nearer** of it and stereo (ignored if
under half the stereo value). It assumes a flat road and a level camera. It is **off** by default and not used: replaying
logged simulator drives through the whole planner showed no gain below 16 m and more too-short distances.

**Latency stamp:** the `header.stamp` of `/hil/planner/cmd` and `/hil/cmd_drive` is the stamp of the **image** the command is
based on, so the bridge can measure image-to-command time (target T4) in simulator time.

**Driving state machine** (planner), highest priority first; the safety node's latched e-stop is above all of it:

| State | Entered when | Command | Left when |
|---|---|---|---|
| FAULT | no new result for 0.3 s, image older than 0.5 s, or speedometer silent | 0 | 3 healthy results in a row |
| STOP_WAIT | a person/cyclist inside the stop distance, a hard brake is needed, or standing behind something | 0 | clear for 1.0 s; standing: the gap has grown 0.8 m, or is 5 m or more, and stayed so for 1.0 s (the second condition: a distance held while standing must not trap the car) |
| SLOW | something ahead that gentle braking can handle | falls at most 2.0 m/s² | no need to slow for 1.0 s |
| DRIVE | way clear | rises up to cruise: 2.5 m/s² on an open road, less the nearer the closest thing in the lane (1.0 m/s² from about 15.7 m, where slowing for it would start; full rate from about 30.7 m) | |

SLOW aims at the speed from which 2.0 m/s² braking, after 0.8 s, still stands 3.5 m short (starts about 15.5 m ahead of the
bumper at 20 km/h). The hard backstop (`v·0.5 + v²/7 + 3 m`) acts at once, with no ramp and no confirmation frames.
A vehicle seen to be moving is followed about 2 s behind (see [benchmarks](benchmarks.md#following-a-moving-car); target T6 is not yet scored). The emergency brake still treats every vehicle as standing.

**What the planner does with an object in the lane**:

| Object | Rule |
|---|---|
| Person or cyclist, in the lane or about to be | Within the stopping distance from cruise speed (about 10 m): brake and **wait**. No creeping towards them; drive on 1 s after they have left |
| Person or cyclist **beside** the lane (nearer edge within 3.0 m of the camera axis) who has **not** crossed it, moving or not | Slow towards them and pass at 1.5 m/s: they may step in. No waiting for ever. A dive from right beside the car cannot be stopped for by any driver |
| Vehicle with something nearer over its box (a person walking in front) | Use that reading now (never farther than it says), but do not remember it: the stereo inside the box may be measuring the thing in front |
| Anything else | Brake hard only when the speed the car has now requires it; otherwise SLOW gently, standing about 3.5 m behind |
| An object missing from a result or two | Kept for 0.5 s |

Distances are noisy beyond about 11 m (1–2 px of disparity), so one reading never decides: nearer readings of the last
second count, an object that looks no smaller cannot have become much farther, a person cannot be farther than a 2.0 m
tall person of that box height, and a standing car does not accept farther readings while the box is unchanged (position, height and width).
A track continues only with its own kind of object (vehicle, two-wheeler, person).
Known limit: stereo inside the box of a partly hidden car can read whatever hides it.

## Board code

Each `*_node.py` only passes ROS messages in and out; what decides is in the files below it, which need no ROS and are
tested on their own.

| File in `src/` | Job |
|---|---|
| `stereo_yolo_node.py` | Detection, a stereo distance per box, and the lane work (`stereo_geom`, `lane_geom`, `junction_vision`) |
| `planner_node.py` | ROS side of the driver |
| `driver.py` | Brings the parts together into one command. The junction and the LiDAR may only lower the planner's speed |
| `planner_logic.py` | Driving state machine: drive, slow, stop and wait, fault. Also the safety gate |
| `road_users.py` | Who is on the road: tracking, distance filtering, who is in or about to enter our lane |
| `junction.py` | Junction stages: approach, waiting, crossing, done, lost |
| `junction_vision.py` | Stop line, traffic light heads and the straight lane ahead, from the image |
| `lidar_geom.py` | Anything solid in our lane, from the front LiDAR |
| `lane_geom.py` | Lane from painted lines, and steering along it |
| `odometry_node.py`, `odometry.py` | Own motion from rear wheels and gyro |
| `safety_node.py` | Latched emergency stop and command watchdog |
| `hil_input_node.py` | Simulator stereo into the camera driver's image layout |
| `car.py`, `node_main.py` | The car's dimensions; how every node starts and stops |

While crossing a junction the planner also publishes the straight line it is holding (`/hil/planner/held`), so that
perception searches for the far lane from it.

## Compute allocation

| Resource | Work | Budget | Measured so far |
|---|---|---|---|
| **BPU** | YOLO11m 640x640 | ≤ 45 ms | 40.5 ms (`hrt_model_exec`, 1 thread) |
| **BPU** | StereoNet (2nd workload) | ≤ 60 ms | Not measured on this board yet (docs: ~15–23 fps) |
| **CPU (8x A55)** | `hil_input` conversion, per-box stereo, planner, safety, ROS 2 | ≤ 4 cores | Per-box stereo in Python on a thread pool: about 4 + 12 ms per object on the board (stage timing, simulator drives) |
| **GDC / codec (hardware)** | Rectification (real camera), JPEG for the browser view | — | Used by `mipi_cam`, `hobot_codec` |
| **Laptop (justified off-board)** | Simulator, traffic, ground truth, scoring | — | The simulator cannot run on the board, and ground truth must stay off it |

## ROS 2 graph

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figures/ros_graph_dark.svg">
  <img src="figures/ros_graph_light.svg" alt="ROS 2 graph: laptop bridge and scorer; RDK X5 hil_input, stereo_yolo, StereoNet, planner and safety. Solid boxes are built, dashed are planned">
</picture>

<details>
<summary><b>Topic table (types and rates)</b></summary>

| Topic | Type | Publisher → subscriber | Rate |
|---|---|---|---|
| `/hil/stereo/left/image_raw`, `/hil/stereo/right/image_raw` | `sensor_msgs/Image` bgr8 640x352 | ros_bridge → hil_input | 14 Hz (measured) |
| `/hil/stereo/{left,right}/camera_info` | `sensor_msgs/CameraInfo` (fx 284.1, B 0.08 m) | ros_bridge → hil_input | 14 Hz |
| `/clock` | `rosgraph_msgs/Clock` | ros_bridge → all | sim step |
| `/image_combine_raw` | `sensor_msgs/Image` nv12 (left over right) | hil_input or mipi_cam → stereo_yolo, StereoNet | 14 Hz sim / 30 Hz camera |
| `/stereo_yolo/detections` | `ai_msgs/PerceptionTargets` (class, roi, `distance_m`) | stereo_yolo → planner, websocket | ≥ 10 Hz target |
| StereoNet depth (topic per `hobot_stereonet`) | `sensor_msgs/Image` depth | StereoNet → planner, scorer | ≥ 10 Hz target |
| `/hil/ego/speed` | `std_msgs/Float32` m/s (the car's speedometer) | ros_bridge → planner | 50 Hz (sim time) |
| `/hil/planner/cmd` | `ackermann_msgs/AckermannDriveStamped` | planner → safety | 15 Hz |
| `/hil/cmd_drive` | `ackermann_msgs/AckermannDriveStamped` | safety → ros_bridge | 15 Hz |
| `/hil/estop` | `std_msgs/Bool` (latched) | operator → safety | on demand |
| `/hil/ground_truth/odom` | `nav_msgs/Odometry` | ros_bridge → scorer only | 14 Hz |
| `/hil/ground_truth/depth` | `sensor_msgs/Image` 32FC1 m, planar Z, pixel-aligned with the left image | ros_bridge → scorer only | 14 Hz |
| `/stereo_yolo/perf` | `std_msgs/String` (JSON timings) | stereo_yolo → logger | per frame |

</details>

Middleware: CycloneDDS, `ROS_DOMAIN_ID=7`, laptop on Jazzy, board on Humble. Cross-distro `sensor_msgs/Image` and
`ackermann_msgs` verified from a Humble container: 14 Hz, all stamps, 0 → 3 → 0 m/s. One CycloneDDS start-up warning is
open, with no data loss.

## Why Webots

Webots gives a pixel-exact depth image (RangeFinder) from the same pose and field of view as the left camera, and it
runs SUMO traffic. That's what makes per-pixel scoring possible. The ground truth was verified with a photometric
warp test (best fit: scale 1.00, offset 0.0 px, row shift 0) in both worlds.

## The simulated world

| City world (traffic, pedestrian crossing) | San Francisco world |
|---|---|
| ![City world with the stereo camera views inset](images/09_sim_city.jpg) | ![San Francisco world](images/10_sim_sf.jpg) |
