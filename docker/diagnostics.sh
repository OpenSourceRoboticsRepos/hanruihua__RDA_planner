#!/bin/bash
# Runs that explain the judged results; none of them enters a verdict.
export RDA_OUT=${RDA_OUT:-$(mktemp -d)}
L() { timeout 600 /opt/lobca/bin/python docker/rda_eval.py --stack lobca --procs 1 --traj "$RDA_OUT/traj" --out "$RDA_OUT/diag.jsonl" "$@" 2>&1 | grep '^{'; }
V() { timeout 1500 /opt/v1/bin/python docker/rda_eval.py --stack v1 --procs 1 --traj "$RDA_OUT/traj_fix" --out "$RDA_OUT/diag.jsonl" "$@" 2>&1 | grep '^{'; }
for m in 2 4 6 8 10; do
  L --iters 2 --obstacles $m --profile --tag profile
  L --iters 2 --obstacles $m --fix-heading --tag heading
done
# the paper's formula and values: two-sided penalty, rho = 10, eta = 10
L --iters 10 --paper-penalty --ro1 10 --ro2 10 --slack 10 --tag paper_reg
L --iters 10 --paper-penalty --ro1 10 --ro2 10 --slack 10 --min-sd 0.5 --max-sd 0.5 --tag paper_fixed
RDA_FIX_HEADING=1 timeout 300 /opt/v1/bin/python docker/run_example.py v1 reverse/reverse.py 2>&1 | grep '^{'
V --fix-heading --tag heading
V --threshold 0.2 --fix-heading --seeds 0:25 --tag heading_random &
V --threshold 0.2 --fix-heading --seeds 25:50 --tag heading_random &
wait
# easier random scenes: a car fits between any two circles, 5 m free around start and end
for s in 0 5 10 15 20 25; do
  V --threshold 0.2 --tag sparse --spacing 6 --margin 5 --seeds "$s:$((s + 5))" &
  V --threshold 0.2 --tag sparse_heading --fix-heading --spacing 6 --margin 5 --seeds "$s:$((s + 5))" &
  wait
done
