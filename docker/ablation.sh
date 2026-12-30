#!/bin/bash
# Fig. 3e-h: RDA and OBCA with the regularised safety distance, and with it fixed at 0.5 m (-II).
OUT=${RDA_OUT:-$(mktemp -d)}
for p in rda obca; do
  run() { timeout 1500 /opt/v1/bin/python docker/rda_eval.py --stack v1 --planner $p --procs 1 \
      --traj "$OUT/traj" --out "$OUT/ablation.jsonl" "$@" 2>&1 | grep '^{'; }
  run --tag reg
  run --tag fixed --min-sd 0.5 --max-sd 0.5
done
timeout 600 /opt/v1/bin/python docker/rda_eval.py --stack v1 --procs 1 --blind --keep-going --tag blind \
  --traj "$OUT/traj" --out "$OUT/ablation.jsonl" 2>&1 | grep '^{'
