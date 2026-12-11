# Parallax car code in C++

The code that runs on the RDK X5, in C++17, with the same topics, parameters and log lines as the Python nodes in
`src/` and `launch/`.

## Layout

| Folder | Contents |
|---|---|
| `include/parallax_car/` | One header per part; read these first |
| `src/core/` | The car's logic, no ROS: perception, road users, planner, junction, LiDAR, odometry, safety gate, driver. `bpu_detector.cpp` runs the model on the BPU through `libdnn` |
| `src/nodes/` | Five composable ROS 2 nodes that only pass messages |
| `launch/hil.launch.py` | The nodes composed into one multi-threaded container |

The per-box stereo matcher is shared with the Python version: `src/native/box_disparity.cpp`.

## Build

Needs ROS 2 with `ai_msgs`, OpenCV and `nlohmann/json`.

```
tools/build_cpp.sh              # on the board, or on a laptop; builds into cpp_build/
CPP=1 ./deploy.sh rdk           # from the laptop: copy and build on the board
```

On the RDK X5 the BPU detector is built against `libdnn`. On other machines everything builds, but the perception node
cannot start.

## Run

```
IMPL=cpp sim/scenarios/drive_test.sh 120 city                   # board in the loop (after CPP=1 ./deploy.sh rdk)
IMPL=cpp TARGET=laptop sim/scenarios/drive_test.sh 120 city     # laptop: C++ nodes, Python perception stand-in
```

or on the board:

```
source /opt/tros/humble/setup.bash && source ~/parallax/cpp_build/env.sh
ros2 launch ~/parallax/cpp/launch/hil.launch.py drive:=true
```
