# Parallax Town, board in the loop (7 Dec 2026, IST)

Simulator on the laptop (Webots + SUMO), the whole car on the RDK X5 (C++ nodes, YOLO11m + our lane network on the BPU), gigabit
Ethernet. `TARGET=board LINK=eth python3 sim/scenarios/town_suite.py`.

13 of 14 scenarios passed in one run (report `sim/data/suite/1207_213046`). The 14th, lane_loss, failed because the board's perception
did not have the test's camera-blackout switch; added, redeployed, and the scenario passed (`sim/data/suite/1207_220540`).

## Image to command (camera stamp to drive command, wall time, 20,707 commands)

| Car | median | 95th |
|---|---|---|
| moving | 91 ms | 121 ms |
| standing at a signal (a second, zoomed detection pass is run) | 168 ms | 212 ms |

Perception while standing runs YOLO twice per frame (81.5 ms median over all drives, 40 ms while driving).
