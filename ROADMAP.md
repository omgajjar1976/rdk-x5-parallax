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
| ⬜ | Longer board runs and two concurrent workloads | |
| ⬜ | Real-camera distance table at longer range | |
| ⬜ | Demo video and final submission | |
| ⬜ | **Next stage:** 2.0 s following gap, steering on curves, StereoNet in the live loop | |
