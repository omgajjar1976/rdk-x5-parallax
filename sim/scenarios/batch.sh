#!/usr/bin/env bash
# N laptop closed-loop drives, one after the other, then one table.   scenarios/batch.sh <label> [N=8]
cd "$(dirname "$0")/.."
LABEL=$1 N=${2:-8}; B=data/batch/$LABEL; mkdir -p "$B"; : > "$B/runs.txt"
for i in $(seq 1 "$N"); do
  TARGET=${TARGET:-laptop} timeout 400 scenarios/drive_test.sh 150 city > "$B/run$i.log" 2>&1
  d=$(sed -n 's/^logs: //p' "$B/run$i.log" | tail -1)
  [ -n "$d" ] && echo "$d" >> "$B/runs.txt" && echo "run $i/$N -> $d" || { echo "run $i/$N FAILED:"; tail -3 "$B/run$i.log"; }
done
python3 scenarios/run_metrics.py $(cat "$B/runs.txt") --csv "$B/metrics.csv" | tee "$B/summary.txt"
