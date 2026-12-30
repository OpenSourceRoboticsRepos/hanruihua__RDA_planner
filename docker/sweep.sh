#!/bin/bash
# Fig. 5: time per control step against the number of obstacles, RDA and OBCA in turn.
# Usage: sweep.sh [repeats] ; results in $RDA_OUT/sweep.jsonl
OUT=${RDA_OUT:-$(mktemp -d)}
PY=/opt/lobca/bin/python
run() {
  timeout 1200 $PY docker/rda_eval.py --stack lobca --iters 2 --tag "$1" --obstacles "$2" --planner "$3" \
    --procs "$4" --traj "$OUT/traj" --out "$OUT/sweep.jsonl" 2>&1 | grep -v ^INFO | cut -c1-420
}
for rep in $(seq "${1:-2}"); do
  order="2 4 6 8 10"; [ $((rep % 2)) -eq 0 ] && order="10 8 6 4 2"
  for m in $order; do
    run "rep$rep" "$m" rda 4
    run "rep$rep" "$m" obca 1
    run "rep$rep" "$m" rda 1
  done
done
