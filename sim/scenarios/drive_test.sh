#!/usr/bin/env bash
# Closed loop: laptop sim <-> board (hil_input, stereo_yolo, planner, safety) over USB, then score from the truth log.
# Run from anywhere; works inside sim/. Board: BOARD_HOST (ssh name, default rdk), BOARD_IP (default: the RDK USB address),
# the repository deployed with ./deploy.sh to ~/${BOARD_DIR:-parallax}. LINK=eth: wired Ethernet. Laptop stand-in: STANDIN_PYTHON = a Python with ultralytics.
# STEER=true: follow the lane (HIL_END_X=<x> ends after the first bend; HIL_END_AFTER_M=545 after one lap).
# MODEL=<path on the board> runs another detection model.
# TARGET=laptop runs the same four nodes on this laptop instead (perception stand-in, board timing emulated): no board needed.
# Usage: scenarios/drive_test.sh [wall_seconds] [city|sf]     the window opens maximised in the saved layout; WINDOW=min minimises it instead
# wall_seconds is only the upper limit: the run ends once the car has driven and then stood still END_S sim s (default 8).
#        SCENARIO=lead: a car 12 m ahead drives at LEAD_KMH (default 10) once we move, stops dead at the end of the straight.
#        SCENARIO=empty: no pedestrian or parked car in our lane, ends before the bend. ESTOP=<on>,<reset> (sim s): e-stop test
#        HIL_NV12=0 sends two bgr8 images instead of one NV12 pair. HIL_MOVIE=<abs .mp4> records the 3D view
#        DASH=1 opens the dashboard (tools/dashboard.py; DASH_CPP=1 the C++ one); DASH_REC=1 records it too
#        CROSS=<m> (default 19, 0 = off): a pedestrian crosses when the car is that far from the crossing
set -uo pipefail
cd "$(dirname "$0")/.."
SECS=${1:-130} W=${2:-city}
TARGET=${TARGET:-board}
OUT=data/drive/$(date +%m%d_%H%M%S)_$W$([ $TARGET = laptop ] && echo _laptop); mkdir -p "$OUT"
set +u; source /opt/ros/jazzy/setup.bash; set -u
export SUMO_HOME=${SUMO_HOME:-/usr/share/sumo}
command -v nvidia-smi >/dev/null && export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia   # hybrid laptops: use the GPU
export PYTHONWARNINGS="ignore:Module 'rtree'"     # SUMO's note that an optional speed-up library is absent: harmless
export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$PWD/../config/cyclonedds_laptop_${LINK:-usb}.xml
BOARD_HOST=${BOARD_HOST:-rdk} BOARD_DIR=${BOARD_DIR:-parallax}
BOARD_IP=${BOARD_IP:-$([ "${LINK:-usb}" = eth ] && echo 192.168.127.10 || echo 192.168.128.10)}
NODES='[h]il_input_node|[s]tereo_yolo|[p]lanner_node|[s]afety_node'
if [ $TARGET = laptop ]; then
  "${STANDIN_PYTHON:-python3}" -c "import ultralytics" 2>/dev/null || { echo "set STANDIN_PYTHON to a Python that has ultralytics (see sim/standin)"; exit 1; }
  set +u; source standin/env.sh; set -u            # local-only DDS, board message types
  if pgrep -x webots-bin >/dev/null || pgrep -f "$NODES" >/dev/null; then echo "leftover webots or nodes are still running: stop them first"; exit 1; fi
else
  ping -c 1 -W 2 "$BOARD_IP" >/dev/null || { echo "board not reachable at $BOARD_IP: check the ${LINK:-usb} link"; exit 1; }
  if pgrep -x webots-bin >/dev/null || ssh "$BOARD_HOST" "pgrep -f '$NODES' >/dev/null"; then
    echo "leftover webots or board nodes are still running: stop them first"; exit 1; fi
fi
grep -q 'controller "ros_bridge"' worlds/rdk_$W.wbt || { echo "world not built for ros_bridge"; exit 1; }
if [ $TARGET = laptop ]; then
  standin/run_stack.sh "$SECS" > "$OUT/board.log" 2>&1 &
else
  ssh "$BOARD_HOST" "source /opt/tros/humble/setup.bash; cd /dev/shm; timeout -s INT $SECS ros2 launch \$HOME/$BOARD_DIR/launch/hil.launch.py yolo:=true drive:=true dds:=cyclonedds_board_$([ "${LINK:-usb}" = eth ] && echo eth || echo usb).xml cam_height:=${CAM_HEIGHT:-0.0}${MODEL:+ model:=$MODEL} steer:=${STEER:-false} lane_cam_height:=$([ "${STEER:-false}" = true ] && echo 1.70 || echo 0.0)" > "$OUT/board.log" 2>&1 &
fi
BOARD=$!
cat > "$OUT/state_rec.py" <<'PY'
import sys, time, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('state_rec'); f = open(sys.argv[1], 'w')
n.create_subscription(String, '/hil/planner/state', lambda m: (f.write(m.data + '\n'), f.flush()), 200)
from std_msgs.msg import Float32
g = open(sys.argv[1].replace('planner.jsonl', 'speed.jsonl'), 'w'); from rosgraph_msgs.msg import Clock; now = [0.0]
n.create_subscription(Clock, '/clock', lambda m: now.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9), 50)
n.create_subscription(Float32, '/hil/ego/speed', lambda m: g.write('[%.3f, %.3f]\n' % (now[0], m.data)), 100)
import os
from std_msgs.msg import Bool, Empty
estop = [float(v) for v in os.environ.get('ESTOP', '').split(',') if v]
if estop:
    pe, pr = n.create_publisher(Bool, '/hil/estop', 10), n.create_publisher(Empty, '/hil/estop_reset', 10)
t = time.time()
try:
    while rclpy.ok() and time.time() - t < float(sys.argv[2]):
        rclpy.spin_once(n, timeout_sec=0.02)
        if estop and estop[0] <= now[0] < estop[1]:
            pe.publish(Bool(data=True))
        elif estop and now[0] >= estop[1]:
            pr.publish(Empty()); estop = []; open(sys.argv[1].replace('planner.jsonl', 'estop_reset_sent'), 'w').write(str(now[0]))
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
PY
if [ "${SCENARIO:-}" = empty ]; then CROSS=-1000; HIL_CUTIN=away; [ -n "${HIL_END_X:-}${HIL_END_AFTER_M:-}" ] || export HIL_END_Y=-55; fi    # -1000: pedestrians stand at their start
if [ "${SCENARIO:-}" = lead ]; then CROSS=-1000; HIL_CUTIN=lead; export HIL_LEAD_KMH=${LEAD_KMH:-10}; fi
timeout $((SECS + 10)) env ESTOP="${ESTOP:-}" python3 "$OUT/state_rec.py" "$OUT/planner.jsonl" "$SECS" &
REC=$!
if [ "${WINDOW:-}" = min ]; then WM=--minimize; else WM=; fi
# the window as arranged: maximised, camera and depth top left (Webots overwrites both files when it closes)
[ -f layout/rdk_$W.wbproj ] && cp layout/rdk_$W.wbproj worlds/.rdk_$W.wbproj
sed -i '/^\[MainWindow\]/,/^\[/ s/^maximized=.*/maximized=true/' "$HOME/.config/Cyberbotics/Webots-R2025a.conf" 2>/dev/null
HIL_NV12=${HIL_NV12:-1} HIL_MOVIE=${HIL_MOVIE:-} HIL_LAT_LOG=$PWD/$OUT/latency.jsonl HIL_END_STOPPED_S=${END_S:-8} HIL_CROSS_TRIGGER_M=${CROSS:-19} HIL_CUTIN=${HIL_CUTIN:-0} HIL_GT_LOG=$PWD/$OUT/gt.jsonl timeout $((SECS + ${HIL_MOVIE:+180} + 5)) webots --mode=realtime --batch $WM --stdout --stderr worlds/rdk_$W.wbt > "$OUT/sim.log" 2>&1 &
SIM=$!
# DASH=1: the dashboard window next to the run (truth panels from this run's gt.jsonl); DASH_REC=1 also records it (max 5 min)
if [ -n "${DASH:-}" ]; then MODE=$TARGET LINK=${LINK:-usb} ../tools/dashboard.sh --gt "$PWD/$OUT/gt.jsonl" ${DASH_REC:+--record} > "$OUT/dashboard.log" 2>&1 & DASHPID=$!; fi
wait $SIM
[ -n "${DASHPID:-}" ] && kill $DASHPID 2>/dev/null
# the sim is over: stop the board nodes and the recorder now instead of waiting for their time limits
if [ $TARGET = laptop ]; then kill -TERM $BOARD 2>/dev/null; else ssh "$BOARD_HOST" "pkill -INT -f '[h]il[.]launch[.]py'" 2>/dev/null; fi
kill $REC 2>/dev/null
wait $BOARD $REC 2>/dev/null
echo "== planner decisions (changes only, from the board log)"
sed 's/\x1b\[[0-9;]*m//g' "$OUT/board.log" | grep -E "\[planner\]|E-STOP" | sed 's/.*\[planner\]: //' | head -40
grep -h "crossing triggered" "$OUT/sim.log"
echo "== score (true positions)"; python3 scenarios/score_drive.py "$OUT/gt.jsonl" | tee "$OUT/score.txt"
echo "== errors"; sed 's/\x1b\[[0-9;]*m//g' "$OUT/board.log" | grep -E "Error|error:" | grep -v KeyboardInterrupt | head -5
echo "logs: $OUT"
