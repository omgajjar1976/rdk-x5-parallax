#!/usr/bin/env bash
# All live state-machine checks, one after the other.   [TARGET=board] scenarios/fsm_live.sh <label>   (default: laptop stack)
cd "$(dirname "$0")/.."
B=data/batch/$1; mkdir -p "$B"; run() { env TARGET=${TARGET:-laptop} "$@" timeout 400 scenarios/drive_test.sh 150 city > "$B/last.log" 2>&1; sed -n 's/^logs: //p' "$B/last.log" | tail -1; }
scenarios/batch.sh "$1" 10 > "$B/batch.log" 2>&1; echo "== 10 normal drives"; cat "$B/summary.txt"; python3 scenarios/fsm_report.py $(cat "$B/runs.txt")
d=$(run SCENARIO=empty); echo "== empty road $d"; python3 scenarios/fsm_report.py $d
python3 -c "import json,collections; S=[json.loads(l) for l in open('$d/planner.jsonl') if l.endswith(chr(10))]; print('states after the first healthy tick:', dict(collections.Counter(s['state'] for s in S if s['t']>2)))"
d=$(run ESTOP=7,11 CROSS=-1000); echo "== e-stop $d"; python3 scenarios/estop_report.py $d 7 11
d=$(run HIL_BLANK_CAM=7,10 CROSS=-1000); echo "== camera loss $d"; python3 scenarios/fault_report.py $d 7 10
for kmh in 10 10 15; do d=$(run SCENARIO=lead LEAD_KMH=$kmh); echo "== lead $kmh km/h $d"; python3 scenarios/lead_report.py $d; done
