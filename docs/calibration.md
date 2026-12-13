# Parallax: calibration

[Back to the project](../README.md) · [Architecture](architecture.md)

Every value the car needs about its sensors, where it comes from, and how to check it.

## Real stereo camera (GS130W)

Read from the camera's own EEPROM: the node rectifies with the factory values, so there is no chessboard step.

| Quantity | Left | Right |
|---|---|---|
| Raw fx / fy (1280x1088) | 665.01 / 664.88 | 664.76 / 665.03 |
| Raw cx / cy | 640.96 / 542.24 | 638.15 / 542.65 |
| Translation right to left | (-80.019, 0.106, 0.137) mm: baseline **80.02 mm** | |
| Rectified (rotation 90) | f 501.797 px, cx 640.748, cy 542.520 | P[3] = -40153.5 px·mm |

| Check | How | Result |
|---|---|---|
| Rows line up after rectification | textured patches compared between the two images | 83 % of 161 within ±1 px |
| Distance, indoors (26 November) | box at a tape-measured 60 cm | 60.9 cm |
| Distance, rooftop (13 December) | textured bin at 0.6 / 1.2 / 1.8 / 2.4 m | 0.633 / 1.278 / 1.911 / 2.618 m ([details](benchmarks.md#real-camera-against-a-tape-measure)) |

The driver turns its output by `mipi_rotation - 90`: launch with `mipi_rotation:=90.0`, as the launch file here does.

## Simulated camera and LiDAR

The simulator publishes `camera_info` with the values below, and the car reads them from there as it would from a camera.

| Quantity | Value |
|---|---|
| Image | 640x352 per eye, about 15 Hz |
| Rectified fx, fx × baseline | 284.10 px, 22.728 px·m |
| Baseline | 80 mm, as on the GS130W |
| Camera height above the road | 1.70 m (`lane_cam_height`) |
| Front LiDAR | 180 degrees, 8 layers within ±10 degrees, 0.75 m above the road, 40 m |
| Side LiDAR | all round, 6 layers within ±14 degrees, 1.0 m ahead of the rear axle, 1.8 m up, 40 m |

Positions are set in [`sim/ego_car.py`](../sim/ego_car.py). A real car needs these measured on the car.

## BPU model quantisation

The toolchain calibrates INT8 models on sample images, and the result is then checked on the output that is used, not on the
similarity score it reports: see the [lane model tools](../tools/lane_model/README.md) and the YOLO11m build in
[benchmarks](benchmarks.md).
