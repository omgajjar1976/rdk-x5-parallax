# Parallax roadmap

| Status | Milestone | Result |
|---|---|---|
| ✅ | **Stage 1:** board bring-up, GS130W, YOLO11m on the BPU with a stereo distance per box | +1.5 % at 60 cm against a tape measure |
| ✅ | Hardware-in-the-loop base: Webots + SUMO worlds, bridge, pixel-aligned ground truth | Depth checker with built-in self-test |
| ✅ | **Stage 2:** proposal, architecture, engineering plan | Showcase pull request merged |
| ✅ | Closed loop on the board: input node, planner state machine, safety node | The RDK X5 drives the simulated car; emergency-stop and camera-loss tests pass |
| ✅ | Board pipeline speed-up | Perception 171 → 88 ms per result |
| ✅ | Scenario tools: scripted drives, repeatable random traffic, scoring from true positions | In `sim/scenarios/` |
| ✅ | Open code, simulator worlds and quick start | This repository |
| ✅ | Community contributions | 3 pull requests and 2 issues in D-Robotics repositories |
| ✅ | **Stage 3:** C++ composable nodes, lane network, signals and left arrow, routing, lane change, taxi rides | 21 of 21 town scenarios with the board in the loop |
| ✅ | Two concurrent BPU models | YOLO11m and LaneLines |
| ✅ | Real-camera distance to 2.4 m and board load with the camera live | [benchmarks](docs/benchmarks.md) |
| ✅ | Demo video and documentation | [video](https://github.com/omgajjar1976/rdk-x5-parallax/releases/download/v1.0/parallax_demo.mp4) |
| ⬜ | **Next:** steering on tighter curves, StereoNet in the live loop, a physical chassis | |
