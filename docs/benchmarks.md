# Parallax benchmarks on the RDK X5

Every number here was measured on an RDK X5 4 GB (RDK OS 3.5.0, TROS Humble, 8x Cortex-A55, CPU governor
`performance`) unless a line says otherwise. Raw outputs are in [`benchmarks/results/`](../benchmarks/results), and the
scripts are in [`benchmarks/`](../benchmarks). Driving numbers come from the board controlling the simulated car
(hardware-in-the-loop): the cameras, car and road are simulated.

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
per second. The longer scored run is still to be done.

## Where one detection step goes

YOLO11m, 640x352 input, idle board ([script](../benchmarks/split_detect_step.py),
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
