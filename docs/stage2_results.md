# Parallax: the Stage 2 measures, as built and measured

[Back to the project](../README.md) · [Stage 2 proposal](stage2/PROPOSAL.md) · [Benchmarks](benchmarks.md)

The Stage 2 proposal named seven things to measure. This is what each one reads on the finished system.

| Measure | How it was measured | Measured |
|---|---|---|
| T1 Depth error in simulation | every detection's distance against the simulator's true depth, on the board, 14,665 detections | median 6.2 % at 2–5 m, 4.6 % at 5–10 m, 6.4 % at 10–20 m |
| T2 Real-world distance | GS130W against a tape measure | 0.633 / 1.278 / 1.911 / 2.618 m at 0.6 / 1.2 / 1.8 / 2.4 m |
| T3 Perception rate | the board's own frame reports over the scenario run | median 13 results/s; 10 when a signal needs a second look |
| T4 Image to command | camera stamp to drive command, car moving, 16,487 commands | median 106 ms, 95th percentile 152 ms |
| T5 Braking for a person | 10 repeats of the crossing scenario on the board | 10 of 10 stopped, 8.0–9.1 m short |
| T6 Car following | time gap behind a lead car on the board | median 2.29 s, set value 2.0 s |
| T7 Two models on the BPU | both running during every drive | YOLO11m and LaneLines |

LaneLines took StereoNet's place as the second model: driving showed that a distance per detection was enough for the planner,
and that lane lines were the harder need. Records and scripts are in [`benchmarks/`](../benchmarks).
