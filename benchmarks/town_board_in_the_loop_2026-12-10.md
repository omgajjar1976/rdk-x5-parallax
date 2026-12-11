# Parallax Town, board in the loop (10 Dec 2026, IST)

Simulator on the laptop (Webots + SUMO), the whole car on the RDK X5 (C++ nodes, YOLO11m + our lane network on the BPU), gigabit
Ethernet. Commit 26bb9fb. `TARGET=board LINK=eth python3 sim/scenarios/town_suite.py lane_hold ... zebra taxi`.

16 of 16 scenarios passed in one run, 0 checks failed (report `sim/data/suite/1210_214439`): the 14 town scenarios, a person crossing the
car's lane at a zebra (stopped 8.7 m short), and four taxi rides back to back (arrivals at 185, 256, 359 and 521 s of one drive).

## Image to command (camera stamp to drive command, wall time, 27,189 commands)

| Car | median | 95th |
|---|---|---|
| moving | 91 ms | 127 ms |
| standing (a second, zoomed detection pass is run at a signal) | 170 ms | 218 ms |

## Second run, commit c46885c (two brake fixes), 10-11 Dec

16 of 16 passed again, 0 checks failed (report `sim/data/suite/1210_233315`). No drive stands still inside a junction crossing any more.
Image to command over 28,249 commands: moving 89 ms median, 128 ms 95th; standing 171 / 226 ms.
