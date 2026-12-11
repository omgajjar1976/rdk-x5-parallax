# Lane segmentation network: first look (7 Dec 2026, IST)

Model: TwinLiteNet (https://github.com/chequanghuy/TwinLiteNet, MIT), shipped BDD100K weights, no retraining.
Input: 30 left-camera frames from one town drive, one every 3 s, resized to 640x360.

| Measure | Value |
|---|---|
| Parameters | 439,633 |
| Median inference, laptop RTX 4050 (first frame excluded) | 5.1 ms |
| Speed on the X5 BPU | not measured |
| Pixel accuracy against ground truth | not measured |

By eye, on 12 of the frames: lane lines are found on straight road; at junctions and zebra crossings
stop lines and stripes are also marked as lines; the drivable area covers both lanes, so the ego lane
has to be chosen from the lines.

## Against the simulator's truth (same day)

`lane_fit_vs_truth.py` on 195 frames of one straight town drive through one junction, 170 with truth. Network rows use the network's
mask only (no paint fallback).

| Lane points from | Lane found | Centre error at 10 m, median / 95th | Half-width error, median |
|---|---|---|---|
| paint finder | 170/170 | 0.058 / 0.065 m | 0.000 m |
| network 640x352 | 170/170 | 0.005 / 0.018 m | 0.130 m |
| network 320x176 | 169/170 | 0.001 / 0.027 m | 0.176 m |

Compiler's estimate on the X5 BPU (bayes-e, all operators on the BPU): 640x352 55.6 ms, 320x176 8.4 ms. Line output cosine similarity
after quantisation 0.998. Not measured on the board.

## Measured on the RDK X5 (7 Dec 2026, 4 GB board, CPU governor performance)

`hrt_model_exec perf --model_file <bin> --thread_num 1 --frame_count 200` (YOLO alone: 100 frames).

| Run | Average latency |
|---|---|
| lane model 320x176 alone | 8.78 ms (113.8 FPS) |
| YOLO11m 640x640 alone | 34.14 ms (29.3 FPS) |
| both at once, as two processes: lane / YOLO | 37.20 / 39.49 ms (they queue for the BPU) |

The car's perception node runs them one after the other in one callback.

## Accuracy after quantisation: not usable on the X5 (same day)

Line pixels on 30 town frames, against the float model (`tools/lane_model/check_quantized.py`; the board's output matches the compiler's
quantised model, score correlation 0.996).

| Build of the 320x176 model | Line IoU, median | Board latency |
|---|---|---|
| int8 (default) | 0.23 | 8.8 ms |
| int8, per-channel max calibration | 0.29 | not measured |
| all int16 | 0.21 | 9.4 ms |
| int8, the 21 dilated convolutions (spacing 4, 8, 16) on CPU | 0.23 | not measured |
| int16, dilated convolutions on CPU | 0.21 | 120 ms |
| int8, dilated convolutions and attention blocks on CPU | 0.69 | 217 ms |

Compiler stages of the default build: float graph 0.92, calibrated 0.84, quantised 0.23. Per operator, the quantised dilated
convolutions with spacing 4, 8 and 16 differ strongly from the calibrated ones and the errors collapse in the two attention blocks.
Not yet reduced to a minimal reproduction.
