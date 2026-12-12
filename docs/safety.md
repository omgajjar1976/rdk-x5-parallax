# Parallax: scope and safety

[Back to the project](../README.md) · [Architecture](architecture.md)

## Scope

Parallax drives a **simulated** car in a town built for it, with the car's whole software on a real RDK X5. It is not
tested on a real road and is not meant for one. It is built for right-hand traffic, lanes and signals as the town has
them, speeds up to 30 km/h, daylight, and a map of the town. A lane change needs the simulated car's side LiDAR, and the car does not change lanes without it.
The real GS130W camera runs the perception on its own
([setup](setup.md#real-camera)).

## What stops the car

| Layer | Acts when | Effect |
|---|---|---|
| Emergency stop (`/hil/estop`) | An operator publishes `true` | Latched: the car stays braked until `/hil/estop_reset` |
| Safety node watchdog | No planner command for 0.3 s | Speed 0 |
| Planner FAULT | No perception result for 0.3 s, an image older than 0.5 s, or no speedometer | Brake; 3 healthy results to leave |
| Simulator watchdog | No command from the board for 0.5 s | Full brake |
| Limits | Always | Speed 0 to 30 km/h, steering clamped to the car's maximum |

## Stopping it yourself

```bash
export ROS_DOMAIN_ID=7
ros2 topic pub --once /hil/estop std_msgs/msg/Bool "{data: true}"      # brake and hold
ros2 topic pub --once /hil/estop_reset std_msgs/msg/Empty "{}"         # release
```

Ctrl-C on the launch ends the car's nodes; the simulator then brakes on its own.

## Recovery

| Problem | What to do |
|---|---|
| The car stands with `fault` | Check that images and speed arrive: `ros2 topic hz /image_combine_raw /hil/ego/speed` |
| `no command from the board: brake held` | Normal until the board is up; if it stays, check the network and the launch log |
| A drive did not end | Close Webots and stop the nodes before the next one |
| The board stops answering under load | [Board recovery](../tools/board_recovery/README.md) limits memory and restarts the board by itself |
| Power off | `sudo poweroff`, then unplug |
