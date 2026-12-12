# Parallax: interfaces

[Back to the project](../README.md) · [Architecture](architecture.md)

ROS 2 with CycloneDDS, `ROS_DOMAIN_ID=7`. Board: TogetheROS (Humble). Laptop: Jazzy.

## Into the car

| Topic | Type | Carries |
|---|---|---|
| `/hil/stereo/{left,right}/image_raw`, `.../camera_info` | `sensor_msgs/Image`, `CameraInfo` | The stereo pair, 640x352 |
| `/hil/stereo/nv12/image_raw` | `sensor_msgs/Image` | The same pair already in NV12 |
| `/hil/lidar/points` | `sensor_msgs/PointCloud2` (x forward from the rear axle, y left, z up) | Front LiDAR |
| `/hil/lidar_side/points` | `sensor_msgs/PointCloud2` (same frame) | Roof LiDAR that watches the next lane, beside and behind. Not heard: no lane change |
| `/hil/ego/speed` | `std_msgs/Float32`, m/s | Speedometer |
| `/hil/ego/wheels`, `/hil/ego/imu` | `sensor_msgs/JointState`, `Imu` | Rear wheels and gyro |
| `/v2x/signal_plan` | `std_msgs/String` (JSON) | The junctions' signal timetable |
| `/v2x/traffic` | `std_msgs/String` (JSON) | Slow roads, for replanning |
| `/v2x/destination` | `std_msgs/String` (`road,offset`) | A new destination on the way |
| `/hil/estop`, `/hil/estop_reset` | `std_msgs/Bool`, `Empty` | Emergency stop and its reset |

## Out of the car

| Topic | Type | Carries |
|---|---|---|
| `/hil/cmd_drive` | `ackermann_msgs/AckermannDriveStamped` | The command; speed 0 is full brake. Stamped with the image it came from |
| `/hil/planner/state` | `std_msgs/String` (JSON) | What the planner sees and decides, for the dashboard and the records |
| `/hil/planner/indicator` | `std_msgs/String` | Turn indicator: left, right or none |

## Inside the car

| Topic | From → to |
|---|---|
| `/image_combine_raw`, `.../camera_info` | hil_input (or the camera driver) → stereo_yolo |
| `/stereo_yolo/detections` (`ai_msgs/PerceptionTargets`, with `distance_m`) | stereo_yolo → planner |
| `/stereo_yolo/lane`, `/stereo_yolo/lane_mask`, `/stereo_yolo/perf` | stereo_yolo → planner, dashboard |
| `/hil/planner/held`, `/hil/planner/heads` | planner → stereo_yolo: the lane to search from, where the signal heads should be |
| `/hil/odom` | odometry → planner |
| `/hil/planner/cmd` | planner → safety |

## Launch arguments (`cpp/launch/hil.launch.py`)

| Argument | Meaning |
|---|---|
| `map_file`, `route_from`, `route_to` | The town map, start `lane,offset`, destination `road,offset` |
| `steer`, `stop_line` | Lane keeping; signalled junctions |
| `use_lidar`, `use_odom` | Turn a sensor off |
| `lane_change` | Change lanes before a turn (on by default) |
| `model`, `lane_model`, `yolo` | The BPU models; perception on or off |
