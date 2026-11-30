#!/usr/bin/env bash
# The board's four nodes on the laptop (same files as deployed to the board, perception replaced by the stand-in).
# Usage: run_stack.sh [seconds]     EMULATE=false to run the stand-in as fast as the laptop allows
cd "$(dirname "$0")"
set +u; source ./env.sh; set -u
S=../../src; pids=()
S_PID=
stop() {                                         # background jobs ignore INT, so the timer needs TERM
  kill -TERM $S_PID 2>/dev/null; kill -INT "${pids[@]}" 2>/dev/null
  for _ in $(seq 50); do alive=0; for p in "${pids[@]}"; do kill -0 $p 2>/dev/null && alive=1; done; [ $alive = 0 ] && break; sleep 0.1; done
  for p in "${pids[@]}"; do kill -0 $p 2>/dev/null && { echo "run_stack: node $p did not stop in 5 s, killing it"; kill -KILL $p; }; done   # seen: hil_input hung in shutdown
  wait 2>/dev/null
}
trap 'stop; exit 0' INT TERM
for n in hil_input_node safety_node; do python3 $S/$n.py --ros-args -p use_sim_time:=true & pids+=($!); done
# road-contact distance OFF by default (no gain through the whole planner in replay); CAM_HEIGHT=1.70 (simulated camera) tries it
python3 $S/planner_node.py --ros-args -p use_sim_time:=true -p cam_height_m:=${CAM_HEIGHT:-0.0} -p steer:=${STEER:-false} & pids+=($!)
"${STANDIN_PYTHON:-python3}" stereo_yolo_laptop.py --ros-args -p use_sim_time:=true -p emulate_board:=${EMULATE:-true} -p lane_cam_height_m:=$([ "${STEER:-false}" = true ] && echo 1.70 || echo 0.0) & pids+=($!)
sleep "${1:-100000}" & S_PID=$!
wait $S_PID
stop
