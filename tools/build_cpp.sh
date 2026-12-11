#!/usr/bin/env bash
# Build the C++ car code (cpp/) into cpp_build/. Run where it will be used: the RDK X5 or a laptop.
# Uses the board's /opt/tros/humble, or on a laptop sim/standin/env.sh (ROS 2 Jazzy + ai_msgs).
# On the board the perception node uses the BPU library; elsewhere it builds but cannot start.
set -eo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
if [ -f /opt/tros/humble/setup.bash ]; then source /opt/tros/humble/setup.bash; else source sim/standin/env.sh; fi
cmake -S cpp -B cpp_build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$ROOT/cpp_build/install" > /dev/null
grep -q "DNN_LIBRARY:FILEPATH=/" cpp_build/CMakeCache.txt && echo "BPU detector: on" || echo "BPU detector: off (no libdnn here)"
# One compiler needs over 1 GB for these files: two at once made the 3 GB board stall (5 Dec). So: one job below 6 GB of
# RAM, and where systemd allows it a memory limit, so that a compiler that grows too big is stopped, not the machine.
RAM_MB=$(awk '/MemTotal/ {print int($2 / 1024)}' /proc/meminfo)
if [ -z "${JOBS:-}" ]; then if [ "$RAM_MB" -lt 6000 ]; then JOBS=1; else JOBS=$(nproc); fi; fi
LIMIT=()
if [ "$RAM_MB" -lt 6000 ] && sudo -n -E true 2>/dev/null; then
  LIMIT=(sudo -n -E systemd-run --scope --quiet --uid="$(id -u)" --gid="$(id -g)" -p MemoryMax=$((RAM_MB * 4 / 5))M -p MemorySwapMax=0)
fi
echo "building with $JOBS job(s)${LIMIT:+, memory limit $((RAM_MB * 4 / 5)) MB}"
"${LIMIT[@]}" nice -n 10 cmake --build cpp_build -j"$JOBS"
cmake --install cpp_build > /dev/null
# the launch file loads the nodes by name from this index: without it the car starts with no nodes at all
INDEX=cpp_build/install/share/ament_index/resource_index/rclcpp_components/parallax_car
FOUND=$(grep -c '^parallax::' "$INDEX" 2>/dev/null || true)
[ "$FOUND" = 5 ] || { echo "FAILED: ${FOUND:-0} of 5 components registered"; exit 1; }
cat > cpp_build/env.sh <<ENV
export AMENT_PREFIX_PATH="$ROOT/cpp_build/install:\${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$ROOT/cpp_build/install/lib:\${LD_LIBRARY_PATH:-}"
ENV
echo "built $ROOT/cpp_build/install (source cpp_build/env.sh)"
