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
# IMPL=cpp: the C++ nodes from cpp_build (tools/build_cpp.sh); the perception stays the Python stand-in (no BPU here)
BIN=../../cpp_build/install/lib/parallax_car
if [ "${IMPL:-python}" = cpp ]; then
  [ -x $BIN/planner_node ] || { echo "run_stack: build the C++ code first: tools/build_cpp.sh"; exit 1; }
  set +u; source ../../cpp_build/env.sh; set -u
fi
run() { if [ "${IMPL:-python}" = cpp ]; then "$BIN/$1" "${@:2}" & else python3 "$S/$1.py" "${@:2}" & fi; pids+=($!); }
for n in hil_input_node safety_node odometry_node; do run $n --ros-args -p use_sim_time:=true; done
# road-contact distance OFF by default (no gain through the whole planner in replay); CAM_HEIGHT=1.70 (simulated camera) tries it
run planner_node --ros-args -p use_sim_time:=true -p cam_height_m:=${CAM_HEIGHT:-0.0} -p steer:=${STEER:-false} -p stop_line:=${STOP_LINE:-false} -p signal_heads:=${SIGNAL_HEADS:-none} -p map_file:=$([ -n "${ROUTE_FROM:-}" ] && echo "$PWD/../../config/maps/${W:-city}_map.json" || echo none) -p route_from:=${ROUTE_FROM:-none} -p route_to:=${ROUTE_TO:-none} -p use_odom:=${USE_ODOM:-true} -p use_lidar:=${USE_LIDAR:-true} -p lane_change:=${LANE_CHANGE:-false}
"${STANDIN_PYTHON:-python3}" stereo_yolo_laptop.py --ros-args -p use_sim_time:=true -p emulate_board:=${EMULATE:-true} -p lane_cam_height_m:=$([ "${STEER:-false}" = true ] && echo 1.70 || echo 0.0) -p lane_width_m:=${LANE_WIDTH:-5.38} & pids+=($!)
sleep "${1:-100000}" & S_PID=$!
wait $S_PID
stop
