#!/usr/bin/env bash
# The dashboard on the laptop (C++, Qt; built here the first time).
# Usage: tools/dashboard.sh [--gt <run dir>/gt.jsonl] [--record] [--max-record-min N] [--webots]     --build-only just builds it
# MODE=laptop (default when the stand-in runs on this laptop) listens on the local-only link; MODE=board on the wired link
# to the board (LINK=eth, default) or USB (LINK=usb). Recording stays off unless --record or key r.
cd "$(dirname "$0")/.."
set +u; source sim/standin/env.sh; set -u                 # ROS 2 Jazzy + the board's message types
if [ "${MODE:-laptop}" = board ]; then
  export CYCLONEDDS_URI=file://$PWD/config/cyclonedds_laptop_${LINK:-eth}.xml
fi
B=tools/dashboard_cpp/build
{ [ -f $B/Makefile ] || cmake -S tools/dashboard_cpp -B $B; } >&2 && cmake --build $B -j8 >&2 || exit 1
[ "${1:-}" = --build-only ] && exit 0
exec $B/parallax_dashboard "$@"
