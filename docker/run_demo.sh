#!/bin/bash
# Short demo: the paper's Fig. 3 scene (8 obstacles) with the paper's version (v1.0).
#  1. RDA drives the whole path; collisions are checked by docker/checker.py
#  2. the authors' linearised OBCA drives the first 100 steps, to compare the time per step
#  3. negative control: a planner that is not told the obstacles must be caught by the checker
set -u
OUT=${RDA_OUT:-$(mktemp -d)}
F="$OUT/demo.jsonl"
rm -f "$F"
run() { timeout 600 /opt/v1/bin/python docker/rda_eval.py --stack v1 --traj "$OUT/traj" --out "$F" "$@" 2>&1 | grep '^{'; }
run --tag rda --planner rda --procs 1
run --tag obca --planner obca --procs 1 --max-steps 100
run --tag blind --planner rda --procs 1 --blind --keep-going
/opt/v1/bin/python - "$F" <<'PY'
import json
import sys

r = {}
for line in open(sys.argv[1]):
    d = json.loads(line)
    r[d["tag"]] = d
rda, obca, blind = r["rda"], r["obca"], r["blind"]
ratio = obca["wall_mean"] / rda["wall_mean"]
print("[demo] RDA: path end reached %s, %d steps, min clearance %.2f m, %.3f s per step"
      % (rda["success"], rda["steps"], rda["check"]["min_clearance"], rda["wall_mean"]))
print("[demo] OBCA: %.3f s per step (ratio %.1f; paper about 3)" % (obca["wall_mean"], ratio))
print("[demo] negative control flagged as collision: %s" % blind["check"]["collision"])
ok = rda["success"] and ratio >= 2 and blind["check"]["collision"]
print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
sys.exit(0 if ok else 1)
PY
