# Parallax benchmarks on the RDK X5

Every number here was measured on an RDK X5 4 GB (RDK OS 3.5.0, TROS Humble, 8x Cortex-A55, CPU governor
`performance`) unless a line says otherwise. Raw outputs are in [`benchmarks/results/`](../benchmarks/results), and the
scripts are in [`benchmarks/`](../benchmarks). Driving numbers come from the board controlling the simulated car
(hardware-in-the-loop): the cameras, car and road are simulated.

## The town suite on the board

The 21 scenarios on 12 December 2026: 4.2 km driven, 33,971 commands, no collisions. Ten repeats of the crossing drive stopped 8.0 to
9.1 m short of the person.
[Record](../benchmarks/data/board_suite_1212.json) · charts: `python3 tools/make_showcase_figures.py`

![Every path the board drove on the town map](figures/drive_map_light.png)

![Delay from image to command by scenario](figures/scenario_latency_light.png)

![Where one camera frame goes](figures/frame_time_light.png)

## Distance in the simulator

![Distance error against true depth](figures/sim_distance_light.png)

Every detection's stereo distance from the board beside the simulator's true depth for the same pixels, over the whole run.

| True distance | Detections | Median error | 90th percentile |
|---|---|---|---|
| 2 to 5 m | 498 | 6.2 % | 23.8 % |
| 5 to 10 m | 5,349 | 4.6 % | 15.6 % |
| 10 to 20 m | 8,818 | 6.4 % | 17.7 % |

With these cameras one pixel of disparity is about 1.1 m of distance at 5 m and 4.4 m at 10 m, so the matcher works in fractions of
a pixel.

## Following a car

Behind a slower car (4.5 m/s), the planner caps its speed at the gap divided by 2 s. Over one drive on the board (789 samples, from
10 s after setting off) the time gap had a median of 2.3 s, and 80 % of samples lay between 2.0 and 3.0 s.

[Record](../benchmarks/data/sim_distance_1212.json) · [script](../benchmarks/sim_distance_extract.py)

## Board load while driving

![BPU and CPU load over a run](figures/board_load_light.png)

Mean BPU load 42 % (95th percentile 66 %), CPU 19 % across 8 cores, memory 541 MB of 3062 MB, CPU temperature 64 °C. The car's process
takes about one core and 72 MB. [Record](../benchmarks/data/board_load_1212.json) · [sampler](../tools/board_bench.py)

## Real camera against a tape measure

![The rig: RDK X5, GS130W and tape](media/stills/real_camera_rig.jpg)

| Tape | Camera | Frames agree within |
|---|---|---|
| 0.6 m | 0.633 m, 0.626 m | 0.3 cm |
| 1.2 m | 1.278 m | 0.3 cm |
| 1.8 m | 1.911 m | 0.5 cm |
| 2.4 m | 2.618 m | 2.7 cm |

A textured bin on a rooftop in daylight; the box was drawn by hand, because the detector has no class for a bin, and the distance is
from the car's own stereo matcher over 5 frames. A second, live pass along the same tape read 1.231, 1.894 and 2.582 m at 1.2, 1.8 and 2.4 m.
[Record](../benchmarks/data/real_camera_distance_2026-12-13.json) · [live pass](../benchmarks/data/real_camera_live_2026-12-13.json)

| GS130W live on the board, 1280x1088 per eye | |
|---|---|
| Results per second | 7.6 |
| YOLO11m on the BPU / stereo distance, median | 58 ms / 52 ms |
| BPU load, mean / max | 32 % / 52 % |
| CPU, all 8 cores | 71 % (the camera driver takes about 1.9 cores) |
| Memory, temperature | 979 MB of 3062, 68 °C |

[Record](../benchmarks/data/real_camera_load_2026-12-13.json)

![Live view from the board at 2.4 m](media/stills/real_camera_live.jpg)

## Optimisation journey

| Step | What changed | Before → after | Where measured |
|---|---|---|---|
| 1 | Own NV12 letterbox and decode for YOLOv8n | 62.6 → 33 ms per step | Real camera |
| 2 | Vectorised stereo patch grid | 890 → 80 ms per box (worst case) | Real camera |
| 3 | Stereo patch rows on 8 threads, results sent on arrival | perception 171 → 88 ms; 5.4 → 9.4 results/s; image-to-command p95 602 → 292 ms real time | Board in the loop |
| 4 | Simulator sends NV12 (test bench only) | round trip 37 → 11 ms; 8.4 → 10.1 pairs/s | Link test |
| 5 | Gigabit Ethernet instead of USB (test bench only) | 233 → 941 Mbit/s; stereo pair 23.5 → 5.9 ms | Link test |
| 6 | DDS receive buffer sized for 0.7 MB frames at gigabit speed | 3058 → 0 receive-buffer errors per drive; longest gap 1.74 s → 0.20 s | Board in the loop |
| 7 | **Stereo distance in C++** | stereo per frame 32.7 → 4.5 ms | Board, same frames |
| 8 | **Cortex-A55 dot-product instructions in the C++ matcher** | **4.5 → 2.2 ms**; same results | Board, same frames |
| 7 + 8 | Both, while driving | **stereo + message 43 → 6 ms; node 87 → 50 ms; 9.9 → 13.6 results/s** | Board in the loop |
| 9 | **YOLO11m compiled for 640x384** (no padded rows for 640x352 frames) | **model 34.1 → 21.7 ms**; same objects found | Board, same 547 frames |

## Stereo distance in C++

[`src/native/box_disparity.cpp`](../src/native/box_disparity.cpp) is a small library that needs only the C++ standard
library. It computes the same zero-mean normalised cross-correlation as the Python version with exact integer sums.
Python keeps working if the library is not built.

### Alone, same frames and boxes

| Input | Python, 8 threads | C++ library, **1 thread** | Speed-up | Same result |
|---|---|---|---|---|
| Simulator 640x352, 89 frames, 275 boxes, 66 px search: median / p95 per frame | 32.6 / 56.3 ms | **2.2 / 3.7 ms** | **15x** | 275 / 275 |
| Real GS130W 1280x1088 frames, 16 frames, 36 boxes, 260 px search | 20.3 / 31.5 ms | **2.6 / 4.0 ms** | **7.8x** | 36 / 36 |
| Public sample in this repository, 12 frames, 42 boxes: median per frame | 34.8 ms | **2.2 ms** | **16x** | 42 / 42 |

A test ([`tests/test_native_stereo.py`](../tests/test_native_stereo.py)) compares both versions on 746 generated cases,
including image edges and plain areas: same patch counts, largest difference below 0.001 px.

### Check what the compiler really did

The Cortex-A55 can do 16 byte multiply-adds in one instruction (`udot`). With `-mcpu=native`, GCC 11 knew the processor
supports it but generated **no** `udot` from the plain C++ loop (checked with `objdump`). Calling the instruction through
`arm_neon.h` put it in the library and halved the time, with the same results:

| C++ matcher, 89 simulator frames | `udot` instructions in the library | Per frame, median / p95 |
|---|---|---|
| Plain loop | 0 | 4.5 / 7.7 ms |
| `vdotq_u32` | 15 | **2.2 / 3.7 ms** |

**Why one thread beats eight threads of Python.** A box is up to 49 small matches. The Python version calls OpenCV and
NumPy separately for each one, so per-call overhead is a likely cost that the single compiled loop does not have (not
profiled separately). A first C++ prototype that kept OpenCV's matcher reached 4.8 ms with 8 threads
([raw output](../benchmarks/results/stereo_cpp_opencv_prototype.txt)).

**Measure on the target.** The same comparison on an x86 laptop with the OpenCV-based prototype showed only about 1.2x.
The gain depends strongly on the processor, so the numbers above are all taken on the board.

### Live, board in the loop

Same scripted drive (crossing pedestrian, then a parked car), Ethernet link, 30 November 2026
([raw output](../benchmarks/results/live_drives_python_vs_cpp.txt)).

| Measure | Python stereo, 5 drives | C++ stereo (final), 3 drives |
|---|---|---|
| Stereo + result message per frame | 43 ms | **6 ms** |
| Perception node per frame | 87 ms | **50 ms** |
| Results per second | 9.9 | **13.6** |
| Image → planner, simulator time, median / p95 | 110 / 150 ms | **50 / 70 ms** |
| Image → command at the car, simulator time, median / p95 | 140 / 190 ms | **80 / 120 ms** |
| Image → command, real time, median / p95 | 169 / 233 ms | **101 / 135 ms** |
| Collisions | 0 | 0 |
| Gap kept to the pedestrian | 8.2 – 9.1 m | 8.0 – 8.6 m |

In these short drives the image-to-command p95 is inside the project's 150 ms target and the rate is above 10 results
per second. The later run of all 21 scenarios is at the [top of this page](#the-town-suite-on-the-board).

## Where one detection step goes

YOLO11m 640x640, 640x352 frames, idle board ([script](../benchmarks/split_detect_step.py),
[raw](../benchmarks/results/detection_step_parts.txt)).

| Part | Median | p95 |
|---|---|---|
| NV12 letterbox (CPU) | 0.30 ms | 0.33 ms |
| BPU run through the Python runtime | 37.9 ms | 38.0 ms |
| Decode (CPU) | 4.0 ms | 4.7 ms |
| NMS + rescale (CPU) | 0.8 ms | 0.8 ms |

`hrt_model_exec perf` measures 34.1 ms for the model alone. The model itself is now the largest part of the step.

## Model choice: YOLO11m or YOLO11s

Both quantised board models through the node's own code, on the same 547 simulator frames. An object counts as found
when a detection matches a simulator object that is visible in the ground-truth depth
([speed](../benchmarks/results/model_speed_yolo11m_vs_11s.txt),
[accuracy](../benchmarks/results/model_accuracy_yolo11m_vs_11s.txt)).

| Measure | YOLO11m (used) | YOLO11s |
|---|---|---|
| Model alone | 34.1 ms | 16.2 ms |
| Whole detection step, median | 43.1 ms | 26.3 ms |
| All listed objects found | **94.6 %** | 86.0 % |
| Vehicles at 10–20 m | 92.1 % | 94.0 % |
| Vehicles at 20–40 m | **89.9 %** | 79.4 % |
| People at 10–20 m | 100 % | 100 % |
| People at 20–40 m | **96.3 %** | 45.5 % |

**Decision: YOLO11m.** The smaller model is much faster, but finds fewer than half of the distant people. The frames come
from one simulated city road (10 drives), so this compares the two models; it is not a general accuracy score.

## YOLO11m compiled for the camera's shape

The simulator's frames are 640x352. A 640x640 model gets them with 288 rows of padding, 45 % of its input. The same
YOLO11m weights compiled for **640x384** keep every image pixel at the same scale and drop most of the padding.
([speed](../benchmarks/results/model_speed_640x384.txt),
[accuracy](../benchmarks/results/model_accuracy_640x640_vs_640x384.txt))

| Measure on the board | 640x640 (RDK model package) | 640x384 (built here) |
|---|---|---|
| Model alone (`hrt_model_exec perf`, 200 frames) | 34.1 ms | **21.7 ms** |
| Whole detection step, median, 547 frames | 43.0 ms | **29.6 ms** |
| All listed objects found | 1179 / 1246 (94.6 %) | **1179 / 1246 (94.6 %)** |
| Vehicles at 20–40 m | 89.9 % | 90.2 % |
| People at 20–40 m | 96.3 % | 94.8 % (127 vs 129 of 134) |
| Detections matched to no listed object | 464 | 468 |

Compared with the smaller YOLO11s above, which also saves time but loses half of the distant people, matching the input
shape saves time at almost the same accuracy.

**Live, board in the loop** (same scripted drive, 5 drives each; the Python column is from the table above):

| Measure | Python stereo, 640x640 | C++ stereo, 640x384 |
|---|---|---|
| Perception node per frame | 87 ms | **36 ms** |
| Image → planner, simulator time, median / p95 | 110 / 150 ms | **30 / 60 ms** |
| Image → command at the car, simulator time, median / p95 | 140 / 190 ms | **70 / 100 ms** |
| Image → command, real time, median / p95 | 169 / 233 ms | **79 / 114 ms** |
| Results per second | 9.9 | 13.7 |
| Collisions | 0 | 0 |

The result rate stays near 14 per second because the drives are now limited by how fast this test bench sends frames.
Four saved traffic scenarios (random batch seeds 40, 43, 48, 56) also passed with this model.

**Scope.** This build fits 640x352 frames. A 1280x1088 camera frame would be shrunk more in 640x384 than in 640x640
(to 451x384 instead of 640x544), so it needs its own shape, such as 640x544; that has not been built or measured.

**Build it** (x86 Linux; the compiler runs on the CPU, no Docker needed):

```bash
uv venv --python 3.10 x5env
uv pip install --python x5env/bin/python --torch-backend=cpu rdkx5-yolo-mapper==1.0.0 setuptools==80.9.0
# D-Robotics' export_monkey_patch.py and mapper.py: github.com/D-Robotics/rdk_model_zoo, branch rdk_x5,
#   samples/vision/ultralytics_yolo/conversion
python3 tools/export_x5_onnx.py yolo11m.pt <that folder> 384 640
PATH=$PWD/x5env/bin:$PATH x5env/bin/python <that folder>/mapper.py --onnx yolo11m.onnx \
    --cal-images <50 images> --cal-sample-num 50 --output-dir out
```

Calibration used 50 general photos from COCO128, none of the test frames. The compiler was `hb_mapper` 1.24.3, the version
that built the board's own model; float-to-int8 cosine similarity of the six outputs was 0.993 to 0.9999. To drive with
it: `MODEL=/path/on/board/yolo11m_bayese_640x384_nv12.bin sim/scenarios/drive_test.sh`.

## Steering: lane following

[`src/lane_geom.py`](../src/lane_geom.py) finds the painted lines in a top view of the road ahead (flat road, known camera
height), fits the lane as a curve and steers with pure pursuit. No second model is needed. While steering, the planner
judges "in our lane" along that curve. If the lane is missing for more than 1 s the car brakes.
Steering is off by default (`STEER=true`, or `steer:=true` and `lane_cam_height:=1.70` in the launch file).

These early figures come from the **PC stand-in** ([raw](../benchmarks/results/steering_laptop.txt)); the car has since steered every
scenario on the RDK X5. Bend: about 40 m radius, cruise 20 km/h.

| Test | Result |
|---|---|
| Lane found on 547 recorded straight-road frames | 537 (98.2 %) |
| Lane centre error 8 m ahead, median / p95 | 0.08 / 0.09 m |
| Straight, junction and bend, 5 drives: rear-axle offset, median / max | 0.06 / 0.16 m |
| Wheels over a lane line | 0 % of moving frames |
| False brake starts on the bend (cars in the next lane), 5 drives | 0 |
| Car parked in our lane on the bend, 3 drives: stopped behind it at | 3.5 – 3.7 m, no collision |
| Straight scene with a crossing person and parked car, 3 drives | 3 passed |

**Why the lane check must follow the bend.** At 15 m round a 40 m left bend, a straight-ahead corridor misses a car in
our own lane and counts a car in the next lane as in the way ([test](../tests/test_lane_corridor.py)).

## Following a moving car

These figures come from the **PC stand-in**, not the RDK X5 ([raw](../benchmarks/results/following_laptop.txt)).

**Telling a moving car from a parked one.** Following is only safe if a parked car is never taken for a moving one. On
19 logged drives up to a parked car, the speed from stereo-distance slopes read above 1.5 m/s in **37 %** of results.
The distance from the **box height**, with a low percentile of its slopes over 2 s, read so in 0.7 %. With 0.5 s of
confirmation and only boxes at least 22 px tall (about 19 m or nearer), the planner marked 0.10 % of results as moving
on the same drives (6 results in one drive). These settings were chosen on those drives; the live drives below are new.

The **emergency brake is unchanged**: it treats every vehicle as if it stood. Following only changes the gentle plan.

| Lead speed | Time gap before, median | After, median | After, inside 1.6–2.4 s | Full brakes while following |
|---|---|---|---|---|
| 10 km/h (2 drives) | 2.74 s | 2.54 – 2.55 s | 33 – 34 % | 9 per drive |
| 14 km/h (2 drives) | 3.35 – 3.36 s | **2.11 – 2.12 s** | **81 – 86 %** | 1 per drive |
| 18 km/h (2 drives) | not run | 2.82 – 2.95 s | 0 % | 0 – 1 |

- **Lead stops dead** (3 drives, 14 and 18 km/h): stopped 3.6 m behind, no collision.
- **Safety rechecked:** car parked on the bend 3 / 3 stopped 3.6 – 3.7 m behind; crossing person and parked car 3 / 3 passed.
- **10 km/h:** 2 s is 5.6 m there, the same as the emergency distance (3 m plus reaction and braking). The plan keeps
  0.6 m clear of it, so the gap is longer than the target.
- **18 km/h:** the car's cruise limit is 20 km/h, so after the start it closes at only about 0.5 m/s and is still
  catching up when this 137 m test road ends.
- **Long run, 3 drives at 12.6 km/h** (10 s settling, then **62.8 s scored**, about 270 m with bends): time gap median
  **2.07 – 2.10 s**, inside 1.6 – 2.4 s **80 – 81 %** of the time (95th percentile 2.8 – 3.3 s), 7 – 9 full brakes per
  drive, closest 2.8 m, no collision. The median is inside target T6's band; the gap is not inside it all the time. T6
  also names a SUMO lead car; these drives use the scripted lead car.

### Current road scope

The route can be extended to a 548 m lap, but the car's scope ends before the signalled four-way intersection about
291 m along it: the painted lines stop there, and **crossing traffic and traffic lights are not handled**. On an empty
road it stops short of the intersection (3 of 3 drives, no collision) because it no longer sees a lane.

## Simulator link

| Measure | USB (USB 2.0 device) | Gigabit Ethernet |
|---|---|---|
| PC → board, raw TCP | 233 Mbit/s | 941 Mbit/s |
| One NV12 pair, 0.68 MB, median | 23.5 ms | 5.9 ms |

At gigabit speed, 0.68 MB frames overflowed the default 208 KB socket buffer. Raising `net.core.rmem_max` and CycloneDDS's
minimum receive buffer ([ROS 2 DDS tuning](https://docs.ros.org/en/jazzy/How-To-Guides/DDS-tuning.html)) removed the
errors. This speeds up the test bench; a car with its own camera has no such link.

## BPU load while driving

42 samples of `hrut_somstatus` during board-in-the-loop drives (28 November 2026, before the C++ step): BPU load median 29 %, maximum 53 %;
BPU temperature up to 56 °C.

## Reproduce

```bash
tools/build_native.sh                      # needs only g++
python3 tests/test_native_stereo.py        # C++ and Python give the same results
python3 benchmarks/bench_stereo.py         # speed on the included simulator pairs
python3 benchmarks/split_detect_step.py    # on the RDK X5: parts of one detection step
python3 benchmarks/link_speed.py server <board ip>     # on the board
python3 benchmarks/link_speed.py client <board ip>     # on the PC
```
