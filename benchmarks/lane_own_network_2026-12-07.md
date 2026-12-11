# Our lane-line network (7 Dec 2026, IST)

`tools/lane_model/` (train_lane.py). 374,994 parameters, input 320x176, output 160x88. Taught by float TwinLiteNet on simulator frames
(3,169 training frames: town drives and one city lap; one whole town route held out). Simulator roads only.

## Lane against the simulator's truth, held-out route (523 frames, 271 on straight road with truth)

`lane_fit_vs_truth.py`; network rows use the network's mask only.

| Lane points from | Lane found | Centre error at 10 m, median / 95th |
|---|---|---|
| paint finder | 264/271 | 0.332 / 0.332 m |
| TwinLiteNet float, 320x176 | 132/271 | 0.019 / 0.038 m |
| ours | 268/271 | 0.013 / 0.022 m |

In the car (network, then paint): straight road 265/271 frames from the network; in junction areas (no lane lines) 1/252.

## On the RDK X5

| Measure | Value |
|---|---|
| quantised vs float, line IoU median / worst (523 frames, compiler's quantised model) | 0.960 / 0.550 |
| board vs laptop float, line IoU median (100 frames through the C++ node) | 0.962 |
| lane centre at 10 m, board vs laptop, median / worst | 3 / 15 mm |
| BPU latency alone, `hrt_model_exec perf`, 300 frames | 0.59 ms |
| lane step in the node (shrink, BPU, mask, fit), median | 6.2 ms |

## Two models at once (`board_two_models.py`, 30 frames/s camera stream, 30 s, C++ node)

| Output | Rate | Time per frame |
|---|---|---|
| lane (our network, paint fallback) | 18.1 /s | 6.2 ms |
| YOLO11m detections | 18.1 /s | YOLO 40.1 ms; whole frame 54.6 ms |

Memory available while running 2,562 MB; 60 C. The two models run one after the other in one node callback.
