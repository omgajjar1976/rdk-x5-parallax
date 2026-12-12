# Parallax: operating limits, troubleshooting and recovery

[Back to the project](../README.md) · [Scope and safety](safety.md) · [Setup](setup.md#troubleshooting)

## Operating limits

| Limit | What the car does | What to do |
|---|---|---|
| A signal lamp far ahead is only a few pixels | It waits until it has read a green. A left arrow missed in one phase means waiting for the next | Nothing: it fails to the safe side |
| No side LiDAR, or it is not heard | It does not change lanes; the route keeps the lane it is in | Check `ros2 topic hz /hil/lidar_side/points` |
| The next lane stays occupied | It slows to 2 m/s and waits; near the stop line it gives up the change and plans a new route | Nothing |
| No u-turns | A destination behind the car is reached by going round the block | Nothing |
| Only the town's map | Routes, signal heads and lanes come from `config/maps/` | Make a map for a new world |
| Right-hand traffic, daylight, up to 30 km/h | Outside this is not tested | Stay inside it |
| Transparent and plain surfaces give few stereo matches | The distance may be missing for that box; the LiDAR still guards the lane | Nothing |

## When something goes wrong

| What you see | Cause | Recovery |
|---|---|---|
| The car stands with `fault` | Images or speed not arriving | `ros2 topic hz /image_combine_raw /hil/ego/speed`; three good results and it drives |
| The car stands after an emergency stop | The stop is latched | Publish on `/hil/estop_reset` |
| `no command from the board: brake held` | The board is not up, or the network is down | Check the launch log and the link |
| Camera not detected, or the preview is sideways | Cable or rotation setting | [Setup troubleshooting](setup.md#troubleshooting) |
| The board stops answering under load | Memory exhausted | [Board recovery](../tools/board_recovery/README.md) restarts it by itself |

Stopping the car by hand: [safety](safety.md#stopping-it-yourself).
