#!/usr/bin/env bash
# Closed loop: laptop sim <-> board (hil_input, stereo_yolo, planner, safety) over USB, then score from the truth log.
# Run from anywhere; works inside sim/. Board: BOARD_HOST (ssh name, default rdk), BOARD_IP (default: the RDK USB address),
# the repository deployed with ./deploy.sh to ~/${BOARD_DIR:-parallax}. LINK=eth: wired Ethernet. Laptop stand-in: STANDIN_PYTHON = a Python with ultralytics.
# STEER=true: follow the lane (HIL_END_X=<x> ends after the first bend; HIL_END_AFTER_M=545 after one lap).
# MODEL=<path on the board> runs another detection model. USE_ODOM=false ignores wheel+gyro odometry; USE_LIDAR=false ignores the front LiDAR; HIL_STEER_BIAS=<rad> steering error. STOP_LINE=true stops at a junction's stop line. NET_CHECK=22 checks near distances with StereoNet (start it on the board).
# LANE_MODEL=none: on the board, the lane from paint only (default: the lane network when deploy.sh has copied it). LANE_NET=off: same on TARGET=laptop.
# IMPL=cpp drives with the C++ car code (deploy with CPP=1 first; on TARGET=laptop the perception stays the Python stand-in).
# TARGET=laptop runs the same four nodes on this laptop instead (perception stand-in, board timing emulated): no board needed.
# Usage: scenarios/drive_test.sh [wall_seconds] [city|sf]     the window opens maximised in the saved layout; WINDOW=min minimises it instead
# wall_seconds is only the upper limit: the run ends once the car has driven and then stood still END_S sim s (default 8).
#        SCENARIO=lead: a car 12 m ahead drives at LEAD_KMH (default 10) once we move, stops dead at the end of the straight.
#        SCENARIO=empty: no pedestrian or parked car in our lane, ends before the bend. ESTOP=<on>,<reset> (sim s): e-stop test
#        HIL_NV12=0 sends two bgr8 images instead of one NV12 pair. HIL_MOVIE=<abs .mp4> records the 3D view
#        DASH=1 opens the dashboard (tools/dashboard.sh); DASH_REC=1 records it too
#        START_AT_M=<m> starts the car that far along the city route (sf: that far before the signalled crossing, in lane
#        START_LANE=<lane id, default 419633751_1>); ROUTE_FROM='lane,offset' and ROUTE_TO='road,offset' override the world's test route
#        CROSS=<m> (default 19, 0 = off): a pedestrian crosses when the car is that far from the crossing
set -uo pipefail
cd "$(dirname "$0")/.."
SECS=${1:-130} W=${2:-city}; export W
# START_AT_M: begin there instead of at the start (shorter junction tests): metres along the city route, or in SF metres before the crossing's stop line
if [ -n "${START_AT_M:-}" ]; then export HIL_EGO_AT=$(python3 scenarios/start_pose.py "$START_AT_M" $([ "$W" = sf ] && echo sf ${START_LANE:-})) || exit 1; fi
TARGET=${TARGET:-board}
OUT=data/drive/$(date +%m%d_%H%M%S)_$W$([ $TARGET = laptop ] && echo _laptop); mkdir -p "$OUT"
set +u; source /opt/ros/jazzy/setup.bash; set -u
export SUMO_HOME=${SUMO_HOME:-/usr/share/sumo}
command -v nvidia-smi >/dev/null && export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia   # hybrid laptops: use the GPU
export PYTHONWARNINGS="ignore:Module 'rtree'"     # SUMO's note that an optional speed-up library is absent: harmless
export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$PWD/../config/cyclonedds_laptop_${LINK:-usb}.xml
BOARD_HOST=${BOARD_HOST:-rdk} BOARD_DIR=${BOARD_DIR:-parallax}
BOARD_IP=${BOARD_IP:-$([ "${LINK:-usb}" = eth ] && echo 192.168.127.10 || echo 192.168.128.10)}
NODES='[o]dometry_node|[h]il_input_node|[s]tereo_yolo|[p]lanner_node|[s]afety_node|[p]arallax_container'
# the world's settings (worlds/<name>.json): lane width for the car, where its test objects stand, where an empty run ends
setting() { python3 -c "import json,sys; v=json.load(open('worlds/$W.json')).get(sys.argv[1], {}); print(v if not isinstance(v, dict) else ' '.join(f'{k}={x}' for k, x in v.items()))" "$1"; }
[ -f worlds/$W.json ] || { echo "no worlds/$W.json: unknown world $W"; exit 1; }
export LANE_WIDTH=$(setting lane_width_m) SIGNAL_HEADS=$(setting signal_heads) ROUTE_FROM=${ROUTE_FROM:-$(setting route_from)} ROUTE_TO=${ROUTE_TO:-$(setting route_to)}  # the map's signal heads of the approach (worlds/<name>.json)
for kv in $(setting car_env); do name=${kv%%=*}; [ "${SCENARIO:-}" = empty ] || [ -n "${!name:-}" ] || export "$kv"; done
if [ $TARGET = laptop ]; then
  "${STANDIN_PYTHON:-python3}" -c "import ultralytics" 2>/dev/null || { echo "set STANDIN_PYTHON to a Python that has ultralytics (see sim/standin)"; exit 1; }
  set +u; source standin/env.sh; set -u            # local-only DDS, board message types
  if pgrep -x webots-bin >/dev/null || pgrep -f "$NODES" >/dev/null; then echo "leftover webots or nodes are still running: stop them first"; exit 1; fi
else
  ping -c 1 -W 2 "$BOARD_IP" >/dev/null || { echo "board not reachable at $BOARD_IP: check the ${LINK:-usb} link"; exit 1; }
  if pgrep -x webots-bin >/dev/null || ssh "$BOARD_HOST" "pgrep -f '$NODES' >/dev/null"; then
    echo "leftover webots or board nodes are still running: stop them first"; exit 1; fi
fi
IMPL=${IMPL:-python}
if [ "$IMPL" = cpp ]; then LAUNCH="source \$HOME/$BOARD_DIR/cpp_build/env.sh; ros2 launch \$HOME/$BOARD_DIR/cpp/launch/hil.launch.py"
else LAUNCH="ros2 launch \$HOME/$BOARD_DIR/launch/hil.launch.py"; fi
grep -q 'controller "ros_bridge"' worlds/rdk_$W.wbt || { echo "world not built for ros_bridge"; exit 1; }
if [ $TARGET = laptop ]; then
  standin/run_stack.sh "$SECS" > "$OUT/board.log" 2>&1 &
else
  ARGS="yolo:=true drive:=true dds:=cyclonedds_board_$([ "${LINK:-usb}" = eth ] && echo eth || echo usb).xml cam_height:=${CAM_HEIGHT:-0.0}${MODEL:+ model:=$MODEL}${LANE_MODEL:+ lane_model:=$LANE_MODEL}${LANE_BLACKOUT:+ lane_blackout:=$LANE_BLACKOUT}${NET_CHECK:+ net_check_m:=$NET_CHECK}${STOP_LINE:+ stop_line:=$STOP_LINE}${SIGNAL_HEADS:+ signal_heads:=$SIGNAL_HEADS}${ROUTE_FROM:+ map_file:=\$HOME/$BOARD_DIR/config/maps/${W}_map.json route_from:=$ROUTE_FROM route_to:=$ROUTE_TO}${USE_ODOM:+ use_odom:=$USE_ODOM}${USE_LIDAR:+ use_lidar:=$USE_LIDAR}${LANE_CHANGE:+ lane_change:=$LANE_CHANGE} steer:=${STEER:-false} lane_cam_height:=$([ "${STEER:-false}" = true ] && echo 1.70 || echo 0.0) lane_width:=$LANE_WIDTH"
  echo "$ARGS" > "$OUT/launch_args.txt"
  ssh "$BOARD_HOST" "source /opt/tros/humble/setup.bash; cd /dev/shm; ${LAUNCH/ros2 launch/timeout -s INT $SECS ros2 launch} $ARGS" > "$OUT/board.log" 2>&1 &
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
from std_msgs.msg import String as Text
dest = os.environ.get('DEST_AT', '').split(',')  # "sim time,road,offset": a new destination sent once at that time
pd = n.create_publisher(Text, '/v2x/destination', 10) if len(dest) == 3 or os.environ.get('DEST_QUEUE') else None
queue = [r for r in os.environ.get('DEST_QUEUE', '').split(';') if r]  # "road,offset;road,offset": the next one is sent DWELL_S after the planner says arrived at the last
dwell, sent_at, arrived_since = float(os.environ.get('DWELL_S', '10')), [0.0], [None]
import json as _json
def _arrived(m):  # the planner says "arrived" while the car is at its destination
    ok = '"reason": "arrived"' in m.data or '"reason":"arrived"' in m.data
    arrived_since[0] = (arrived_since[0] if arrived_since[0] is not None else now[0]) if ok else None
n.create_subscription(String, '/hil/planner/state', _arrived, 50)
if estop:
    pe, pr = n.create_publisher(Bool, '/hil/estop', 10), n.create_publisher(Empty, '/hil/estop_reset', 10)
if os.environ.get('LIDAR_DUMP'):  # LIDAR_DUMP=<dir>: every scan (car frame, N x 3) saved with its sim time, to see what a LiDAR brake saw
    import numpy as np
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    os.makedirs(os.environ['LIDAR_DUMP'], exist_ok=True)
    n.create_subscription(PointCloud2, '/hil/lidar/points', lambda m: np.save(os.path.join(os.environ['LIDAR_DUMP'], '%09.2f.npy' % now[0]), point_cloud2.read_points_numpy(m, field_names=['x', 'y', 'z'])), qos_profile_sensor_data)
if os.environ.get('DEPTH_CHECK'):  # every box's distance beside the simulator's depth (target T1), into the run's depth.jsonl
    sys.path.insert(0, 'scenarios')
    import depth_rec
    depth_rec.attach(n, sys.argv[1].replace('planner.jsonl', 'depth.jsonl'))
t = time.time()
try:
    while rclpy.ok() and time.time() - t < float(sys.argv[2]):
        rclpy.spin_once(n, timeout_sec=0.02)
        if pd is not None and len(dest) == 3 and now[0] >= float(dest[0]):
            pd.publish(Text(data=f'{dest[1]},{dest[2]}'))
            dest = []
        if queue and arrived_since[0] is not None and now[0] - arrived_since[0] >= dwell and now[0] - sent_at[0] >= 5.0:
            pd.publish(Text(data=queue.pop(0)))  # a ride at a time: the passenger gets out DWELL_S after the planner says "arrived"
            sent_at[0], arrived_since[0] = now[0], None
        if estop and estop[0] <= now[0] < estop[1]:
            pe.publish(Bool(data=True))
        elif estop and now[0] >= estop[1]:
            pr.publish(Empty()); estop = []; open(sys.argv[1].replace('planner.jsonl', 'estop_reset_sent'), 'w').write(str(now[0]))
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
PY
if [ "${SCENARIO:-}" = empty ]; then CROSS=-1000; HIL_CUTIN=away      # -1000: pedestrians stand at their start
  [ -n "${HIL_END_X:-}${HIL_END_AFTER_M:-}" ] || for kv in $(setting empty_env); do export "$kv"; done; fi
if [ "${SCENARIO:-}" = lead ]; then CROSS=-1000; HIL_CUTIN=lead; export HIL_LEAD_KMH=${LEAD_KMH:-10}; fi
# DEPTH_CHECK's recorder reads the board's boxes (ai_msgs): the stand-in workspace has the board's message types (the laptop stack sourced them already)
[ -n "${DEPTH_CHECK:-}" ] && [ "$TARGET" != laptop ] && { set +u; source standin/ros_ws/install/setup.bash; set -u; }
timeout $((SECS + 10)) env ESTOP="${ESTOP:-}" DEST_AT="${DEST_AT:-}" DEST_QUEUE="${DEST_QUEUE:-}" DWELL_S="${DWELL_S:-10}" LIDAR_DUMP="${LIDAR_DUMP:-}" DEPTH_CHECK="${DEPTH_CHECK:-}" python3 "$OUT/state_rec.py" "$OUT/planner.jsonl" "$SECS" &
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
if [ ! -s "$OUT/gt.jsonl" ] || grep -q "controller exited with status: 1" "$OUT/sim.log"; then
  echo "FAILED: the simulator did not run the car. From $OUT/sim.log:"; grep -E "Error|Traceback|not found" "$OUT/sim.log" | grep -v Tessellation | head -8; exit 1; fi
echo "== score (true positions)"; python3 scenarios/score_drive.py "$OUT/gt.jsonl" | tee "$OUT/score.txt"
echo "== errors"; sed 's/\x1b\[[0-9;]*m//g' "$OUT/board.log" | grep -E "Error|error:" | grep -v KeyboardInterrupt | head -5
echo "logs: $OUT"
