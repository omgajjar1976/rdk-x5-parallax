# RDK X5 in the loop, city, Python vs C++ (5-6 Dec 2026)

Gigabit link, yolo11m 640x384. Python drives: hidden display. C++ drives: main screen with dashboard, so timing is
not strictly like for like. CPU/memory missing for the first three C++ drives (sampler lost in a board reset).
Python junction: did not cross (casebook 47).

```
== python_city_box: PASS | collisions 0 | box 3.57 m
   results/s (sim) 15.0 | image->command sim p50/p95 80/110 ms, wall 96/163 ms | node fps 13.4, model 29.8, stereo 3.7, total 47.4 ms
   cpu/mem: total 266% 337MB (hil_input_node 50% 76MB, odometry_node 42% 48MB, planner_node 70% 74MB, safety_node 30% 31MB, stereo_yolo_node 74% 109MB)
== python_city_junction: FAIL did not cross on green | collisions 0 | crossed on None, max offset 0.04 m
   results/s (sim) 14.8 | image->command sim p50/p95 80/120 ms, wall 99/160 ms | node fps 12.7, model 30.2, stereo 9.2, total 55.2 ms
   cpu/mem: total 207% 340MB (hil_input_node 37% 76MB, odometry_node 29% 48MB, planner_node 56% 75MB, safety_node 27% 31MB, stereo_yolo_node 59% 111MB)
== python_city_follow: PASS | collisions 0 | time gap 1.97 s, 89 % inside, 2 full brakes
   results/s (sim) 14.8 | image->command sim p50/p95 70/110 ms, wall 89/136 ms | node fps 12.9, model 30.0, stereo 4.1, total 46.3 ms
   cpu/mem: total 232% 338MB (hil_input_node 42% 75MB, odometry_node 33% 48MB, planner_node 65% 75MB, safety_node 29% 31MB, stereo_yolo_node 64% 110MB)
== python_city_estop: PASS | collisions 0 | E-STOP PASS
   results/s (sim) 15.0 | image->command sim p50/p95 70/100 ms, wall 82/117 ms | node fps 13.5, model 30.4, stereo 5.8, total 36.2 ms
   cpu/mem: total 267% 334MB (hil_input_node 50% 75MB, odometry_node 41% 48MB, planner_node 70% 74MB, safety_node 42% 31MB, stereo_yolo_node 65% 106MB)
== python_city_blank: PASS | collisions 0 | CAMERA-LOSS FAULT TEST PASS
   results/s (sim) 13.1 | image->command sim p50/p95 70/100 ms, wall 80/113 ms | node fps 12.7, model 30.3, stereo 6.1, total 36.4 ms
   cpu/mem: total 241% 334MB (hil_input_node 45% 75MB, odometry_node 41% 48MB, planner_node 66% 74MB, safety_node 30% 31MB, stereo_yolo_node 60% 106MB)

== cpp_city_scene: PASS | collisions 0 | pedestrian 8.54 m, parked car 3.71 m
   results/s (sim) 15.0 | image->command sim p50/p95 50/80 ms, wall 57/92 ms | node fps 13.7, model 25.3, stereo 2.2, total 31.2 ms
   cpu/mem: total 0% 0MB ()
== cpp_city_box: PASS | collisions 0 | box 3.57 m
   results/s (sim) 15.2 | image->command sim p50/p95 50/80 ms, wall 58/88 ms | node fps 13.1, model 25.2, stereo 1.4, total 30.5 ms
   cpu/mem: total 0% 0MB ()
== cpp_city_junction: PASS | collisions 0 | crossed on green, max offset 0.38 m
   results/s (sim) 15.1 | image->command sim p50/p95 50/80 ms, wall 52/88 ms | node fps 13.8, model 25.2, stereo 1.7, total 30.6 ms
   cpu/mem: total 0% 0MB ()
== cpp_city_follow: PASS | collisions 0 | time gap 1.94 s, 98 % inside, 4 full brakes
   results/s (sim) 15.0 | image->command sim p50/p95 50/80 ms, wall 59/87 ms | node fps 13.7, model 25.2, stereo 1.5, total 30.0 ms
   cpu/mem: total 46% 52MB (container 46% 52MB)
== cpp_city_estop: PASS | collisions 0 | E-STOP PASS
   results/s (sim) 15.1 | image->command sim p50/p95 50/80 ms, wall 52/86 ms | node fps 13.7, model 25.2, stereo 2.3, total 27.5 ms
   cpu/mem: total 42% 51MB (container 42% 51MB)
== cpp_city_blank: PASS | collisions 0 | CAMERA-LOSS FAULT TEST PASS
   results/s (sim) 13.3 | image->command sim p50/p95 40/70 ms, wall 49/78 ms | node fps 13.0, model 25.2, stereo 2.3, total 27.5 ms
   cpu/mem: total 38% 50MB (container 38% 50MB)
```

## SF (both on the main screen with dashboard)
```
== python_sf_scene: PASS | collisions 0 | pedestrian 7.85 m, parked car 3.59 m | driven 52 m | offset from the map lane centre: median 0.01 m, max 0.02 m | lane width the car saw: median 3.48 m | false stops (nothing in path): 0
   results/s (sim) 15.0 | image->command sim p50/p95 60/90 ms, wall 95/148 ms | node fps 9.5, model 29.8, stereo 4.1, total 44.7 ms
   cpu/mem: total 146% 335MB (hil_input_node 25% 75MB, odometry_node 21% 48MB, planner_node 42% 74MB, safety_node 18% 31MB, stereo_yolo_node 39% 107MB)
== python_sf_box: PASS | collisions 0 | box 3.55 m | driven 32 m | offset from the map lane centre: median 0.01 m, max 0.02 m | lane width the car saw: median 3.46 m | false stops (nothing in path): 0
   results/s (sim) 15.0 | image->command sim p50/p95 60/90 ms, wall 91/136 ms | node fps 10.1, model 29.3, stereo 3.2, total 43.2 ms
   cpu/mem: total 143% 337MB (hil_input_node 26% 75MB, odometry_node 21% 48MB, planner_node 38% 75MB, safety_node 17% 31MB, stereo_yolo_node 40% 109MB)
== cpp_sf_scene: PASS | collisions 0 | pedestrian 8.23 m, parked car 3.55 m | driven 52 m | offset from the map lane centre: median 0.01 m, max 0.02 m | lane width the car saw: median 3.48 m | false stops (nothing in path): 0
   results/s (sim) 15.1 | image->command sim p50/p95 40/70 ms, wall 75/128 ms | node fps 9.8, model 25.2, stereo 1.5, total 29.7 ms
   cpu/mem: total 28% 53MB (container 28% 53MB)
== cpp_sf_box: PASS | collisions 0 | box 3.55 m | driven 32 m | offset from the map lane centre: median 0.01 m, max 0.03 m | lane width the car saw: median 3.46 m | false stops (nothing in path): 0
   results/s (sim) 15.0 | image->command sim p50/p95 40/70 ms, wall 73/115 ms | node fps 9.9, model 25.2, stereo 1.0, total 29.2 ms
   cpu/mem: total 21% 51MB (container 21% 51MB)
```
